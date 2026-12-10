"""Native-sim adapter for the shared Wasserverteiler node-behavior model."""

from __future__ import annotations

import json
import logging
import os
import socket
import threading
import time
from typing import Any

import paho.mqtt.client as mqtt

from node_behavior import ValveBehavior, load_profile

LOG = logging.getLogger("wasserverteiler-node-behavior")


class NativeSimAdapter:
    def __init__(
        self,
        client: mqtt.Client,
        hall_socket: socket.socket,
        profile: dict[str, Any],
        garden_id: str,
        module_id: str,
        *,
        hall_udp_port: int = 46010,
    ):
        self.client = client
        self.hall_socket = hall_socket
        self.profile = profile
        self.behavior = ValveBehavior(profile)
        self.garden_id = garden_id
        self.module_id = module_id
        self.base = f"garden/{garden_id}/modules/{module_id}"
        self.configuration_topic = f"{self.base}/input/node_configuration"
        self.power_topic = f"garden/{garden_id}/modules/io-1/state/gpio/outputs"
        self.hall_udp_address = ("127.0.0.1", hall_udp_port)
        self.power_enabled = bool(
            profile["node_configuration"]["power"].get("enabled", True)
        )
        self.external_power = True
        self.lock = threading.RLock()
        self.last_angles: dict[str, float] = {}
        self.last_effective_relays: dict[str, bool] = {}
        self.last_hall_sent_at = 0.0
        self.latest_relay_payload: bytes | None = None
        self.output_topics: dict[int, str] = {}

    def configure_gpio_topics(self, specs: list[str], garden: str) -> None:
        for spec in specs:
            port_text, topic_path = spec.split("=", 1)
            port = int(port_text)
            topic = topic_path.replace("{garden}", garden)
            self.output_topics[port] = topic

    def on_connect(self, client, userdata, flags, reason_code, properties):
        if int(getattr(reason_code, "value", reason_code)) != 0:
            LOG.error("Dashboard MQTT connection failed: %s", reason_code)
            return
        client.subscribe(self.configuration_topic, qos=1)
        client.subscribe(self.power_topic, qos=1)
        LOG.info("Subscribed to node configuration %s and power %s",
                 self.configuration_topic, self.power_topic)

    def on_message(self, _client, _userdata, message):
        if message.topic == self.configuration_topic:
            try:
                values = json.loads(message.payload.decode("utf-8"))
                if not isinstance(values, dict):
                    raise ValueError("configuration must be a JSON object")
                with self.lock:
                    self.behavior.configure(values)
                    power_setting = values.get("power_enabled")
                    if power_setting is not None:
                        if not isinstance(power_setting, bool):
                            raise ValueError("power_enabled must be boolean")
                        self.power_enabled = power_setting
                LOG.info("Applied dashboard node configuration")
            except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError) as exc:
                LOG.warning("Ignoring invalid node configuration: %s", exc)
            return
        if message.topic == self.power_topic:
            payload = bytes(message.payload)
            if len(payload) >= 8 and all(value in (0, 1) for value in payload[:8]):
                with self.lock:
                    self.external_power = payload[1] == 1
            else:
                LOG.warning("Ignoring invalid valve-supply GPIO snapshot")

    def receive(self, port: int, stop: threading.Event) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", port))
        sock.settimeout(0.5)
        topic = self.output_topics.get(port, f"garden/{self.garden_id}/modules/{self.module_id}/state/gpio/unknown")
        LOG.info("Receiving native GPIO UDP port %d for %s", port, topic)
        try:
            while not stop.is_set():
                try:
                    payload, _ = sock.recvfrom(64)
                except TimeoutError:
                    continue
                if not payload or any(value not in (0, 1) for value in payload):
                    LOG.warning("Ignoring invalid GPIO snapshot on UDP port %d", port)
                    continue
                self.client.publish(topic, payload, qos=1, retain=True)
                if port == 46009 and len(payload) >= 4:
                    self.process_relay_snapshot(payload)
        finally:
            sock.close()

    def process_relay_snapshot(self, payload: bytes, now: float | None = None) -> None:
        with self.lock:
            self.latest_relay_payload = bytes(payload[:4])
        self.update_model(payload[:4], now=now)

    def tick(self, now: float | None = None) -> None:
        """Advance the valve model between event-driven GPIO snapshots."""
        with self.lock:
            payload = self.latest_relay_payload
        if payload is not None:
            self.update_model(payload, now=now)

    def update_model(self, payload: bytes, *, now: float | None = None) -> None:
        with self.lock:
            angles, halls = self.behavior.update(
                list(payload[:4]),
                self.power_enabled and self.external_power,
                now=now,
            )
            hall_values = bytes(
                1 if halls.get(name, False) else 0
                for name in ("hall1", "hall2")
            )
            # Re-send occasionally to cover simulator startup/socket races,
            # while deriving Hall values from angle on every model tick.
            sent_at = time.monotonic()
            if sent_at - self.last_hall_sent_at >= 0.1:
                self.hall_socket.sendto(hall_values, self.hall_udp_address)
                self.last_hall_sent_at = sent_at
            for valve, angle in angles.items():
                # MQTT angles are displayed to a tenth of a degree; rounding
                # 359.96 upward would emit 360.0, outside the model's [0, 360)
                # interval and rejected by the dashboard.
                reported_angle = min(round(angle, 1), 359.9)
                if self.last_angles.get(valve) != reported_angle:
                    topic = f"{self.base}/state/valve/{valve}/degree"
                    self.client.publish(
                        topic, f"{reported_angle:.1f}", qos=1, retain=True
                    )
                    self.last_angles[valve] = reported_angle
            for valve, relay_states in self.behavior.effective_relay_states.items():
                for direction, active in relay_states.items():
                    topic = (
                        f"{self.base}/state/valve/{valve}/"
                        f"effective-relay/{direction}"
                    )
                    if self.last_effective_relays.get(topic) != active:
                        self.client.publish(
                            topic, "ON" if active else "OFF", qos=1, retain=True
                        )
                        self.last_effective_relays[topic] = active


def main() -> None:
    logging.basicConfig(level=logging.INFO)
    garden = os.environ.get("GARDEN_ID", "garden-1")
    module = os.environ.get("MODULE_ID", "wasserverteiler-1")
    specs = os.environ["GPIO_TOPICS"].split(",")
    hall_input_port = int(os.environ.get("HALL_INPUT_UDP_PORT", "46010"))
    profile = load_profile()
    hall_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    client = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2,
        client_id=os.environ["MQTT_CLIENT_ID"],
        clean_session=True,
    )
    client.reconnect_delay_set(min_delay=1, max_delay=30)
    adapter = NativeSimAdapter(
        client, hall_socket, profile, garden, module, hall_udp_port=hall_input_port
    )
    adapter.configure_gpio_topics(specs, garden)
    client.on_connect = adapter.on_connect
    client.on_message = adapter.on_message
    client.connect(
        os.environ.get("MQTT_HOST", "dashboard-mqtt"),
        int(os.environ.get("MQTT_PORT", "1883")),
        keepalive=30,
    )
    client.loop_start()
    stop = threading.Event()
    workers = []
    try:
        def advance_model() -> None:
            while not stop.wait(0.01):
                adapter.tick()

        model_worker = threading.Thread(target=advance_model, daemon=True)
        model_worker.start()
        workers.append(model_worker)
        for port in adapter.output_topics:
            worker = threading.Thread(
                target=adapter.receive, args=(port, stop), daemon=True
            )
            worker.start()
            workers.append(worker)
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        for worker in workers:
            worker.join(timeout=1)
        client.loop_stop()
        client.disconnect()
        hall_socket.close()


if __name__ == "__main__":
    main()
