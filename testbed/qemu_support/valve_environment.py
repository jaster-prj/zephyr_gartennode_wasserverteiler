"""QMP adapter for two independently modeled Wasserverteiler valve devices."""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path
from typing import Any

TESTBED_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TESTBED_ROOT))
from node_behavior import load_profile  # noqa: E402


DEVICE_TYPE = "gartennode-wasserverteiler-valve"
VALVE_IDS = ("home_supply", "cistern_supply")
RELAY_ORDER = (
    ("home_supply", "open"),
    ("home_supply", "close"),
    ("cistern_supply", "open"),
    ("cistern_supply", "close"),
)


def _gpio_pin(name: str) -> tuple[str, int]:
    match = re.fullmatch(r"P([A-K])(\d{1,2})", name)
    if not match:
        raise ValueError(f"invalid GPIO pin {name!r}")
    port, bit = match.groups()
    return port.lower(), int(bit)


class QemuEnvironmentAdapter:
    """Forward configuration and GPIO relay inputs to two QEMU valve devices."""

    def __init__(
        self,
        qmp: Any,
        profile: dict[str, Any] | None = None,
        *,
        power_enabled: bool | None = None,
        now: float | None = None,
        error_configuration: dict[str, Any] | None = None,
    ):
        del now  # QEMU virtual time advances each valve's rotor.
        self.qmp = qmp
        self.profile = profile or load_profile()
        self.config = json.loads(json.dumps(self.profile["node_configuration"]))
        self.power_enabled = (
            bool(self.config["power"]["enabled"])
            if power_enabled is None
            else bool(power_enabled)
        )
        self._relay_specs = self.config["relay_mapping"]
        self._relay_pins = {
            int(spec["output_index"]): _gpio_pin(spec["gpio"])
            for spec in self._relay_specs.values()
        }
        self._relay_by_valve = {
            valve: {
                direction: int(spec["output_index"])
                for spec in self._relay_specs.values()
                if spec["valve"] == valve
                for direction in (spec["direction"],)
            }
            for valve in VALVE_IDS
        }
        self._angles = {
            name: float(spec["initial_degree"])
            for name, spec in self.config["valves"].items()
        }
        self._device_ids = {
            valve: f"wasserverteiler_{valve}" for valve in VALVE_IDS
        }
        self._created = False
        self._node_configuration_payload = json.dumps(self.config)
        self._error_configuration = dict(error_configuration or {})
        self.configure({})

    def _set(self, valve: str, prop: str, value: Any) -> None:
        self.qmp.set_property(f"/objects/{self._device_ids[valve]}", prop, value)

    @property
    def angles(self) -> dict[str, float]:
        for valve, object_id in self._device_ids.items():
            self._angles[valve] = float(
                self.qmp.get_property(f"/objects/{object_id}", "current-degree")
            )
        return dict(self._angles)

    @property
    def hall_levels(self) -> dict[str, bool]:
        levels: dict[str, bool] = {}
        for hall, spec in self.config["hall_sensors"].items():
            valve = spec["valve"]
            levels[hall] = bool(
                self.qmp.get_property(
                    f"/objects/{self._device_ids[valve]}", "hall-level"
                )
            )
        return levels

    def set_power(self, enabled: bool) -> None:
        self.power_enabled = bool(enabled)
        for valve in VALVE_IDS:
            self._set(valve, "power-enabled", self.power_enabled)

    def configure(self, values: dict[str, Any]) -> None:
        """Forward the complete node configuration and device-specific settings."""
        if values:
            self._node_configuration_payload = json.dumps(values)
        self._apply_configuration(values)

    def set_error_configuration(self, values: dict[str, Any]) -> None:
        """Forward per-relay stuck-contact faults to both valve devices."""
        if not isinstance(values, dict):
            raise ValueError("ERROR-configuration must be a JSON object")
        allowed = {
            "none",
            "normal",
            "stays_open",
            "stay_open",
            "stays-open",
            "stay-open",
            "stuck_open",
            "stays_closed",
            "stay_closed",
            "stay_close",
            "stays-closed",
            "stay-closed",
            "stuck_closed",
        }
        for relay, defect in values.items():
            normalized = (
                defect.strip().lower().replace(" ", "_")
                if isinstance(defect, str) else ""
            )
            if relay not in self._relay_specs or normalized not in allowed:
                raise ValueError(
                    "ERROR-configuration values must name relays and use "
                    "none, stays_open, or stays_closed"
                )
        self._error_configuration = dict(values)
        payload = json.dumps(self._error_configuration)
        for valve in VALVE_IDS:
            self._set(valve, "ERROR-configuration", payload)

    def _apply_configuration(self, values: dict[str, Any]) -> None:
        # Dashboard payloads are deltas; preserve the profile's public schema
        # while converting only electrical/mechanical settings to QOM properties.
        if "travel_time_ms_per_90_degrees" in values:
            self.config["travel_time_ms_per_90_degrees"] = values[
                "travel_time_ms_per_90_degrees"
            ]
        if "hall_tolerance_degrees" in values:
            for spec in self.config["hall_sensors"].values():
                spec["activation_tolerance_degrees"] = values["hall_tolerance_degrees"]
        hall_mapping = values.get("hall_mapping")
        if hall_mapping is not None:
            if (
                not isinstance(hall_mapping, list)
                or len(hall_mapping) != 2
                or set(hall_mapping) != {0, 1}
            ):
                raise ValueError("hall_mapping must assign Hall1 and Hall2 once each")
            for valve, index in zip(VALVE_IDS, hall_mapping):
                self.config["hall_sensors"][f"hall{index + 1}"]["valve"] = valve

        magnets = values.get("magnets_degree", {})
        if not isinstance(magnets, dict):
            raise ValueError("magnets_degree must be an object")
        for valve in VALVE_IDS:
            positions = magnets.get(
                valve,
                self.config["valves"][valve]["magnet_positions_degree"],
            )
            if (
                not isinstance(positions, list)
                or not positions
                or len(positions) > 4
                or any(
                    not isinstance(position, (int, float))
                    or not 0 <= position < 360
                    for position in positions
                )
            ):
                raise ValueError("each valve requires 1..4 magnet positions")
            self.config["valves"][valve]["magnet_positions_degree"] = positions
        field_levels = values.get("hall_field_level")
        if field_levels is not None:
            if (
                not isinstance(field_levels, list)
                or len(field_levels) != 2
                or any(level not in ("high", "low") for level in field_levels)
            ):
                raise ValueError("hall_field_level must contain two high/low values")
            for valve, level in zip(VALVE_IDS, field_levels):
                hall = next(
                    name for name, spec in self.config["hall_sensors"].items()
                    if spec["valve"] == valve
                )
                self.config["hall_sensors"][hall]["field_level"] = level
        relay_mapping = values.get("relay_mapping")
        if relay_mapping is not None:
            if (
                not isinstance(relay_mapping, list)
                or len(relay_mapping) != 4
                or set(relay_mapping) != {1, 2, 3, 4}
            ):
                raise ValueError("relay_mapping must be a permutation of [1,2,3,4]")
            for index, (valve, direction) in zip(relay_mapping, RELAY_ORDER):
                entry = next(
                    item for item in self._relay_specs.values()
                    if item["valve"] == valve and item["direction"] == direction
                )
                entry["output_index"] = index - 1
            self._relay_pins = {
                int(spec["output_index"]): _gpio_pin(spec["gpio"])
                for spec in self._relay_specs.values()
            }
            self._relay_by_valve = {
                valve: {
                    spec["direction"]: int(spec["output_index"])
                    for spec in self._relay_specs.values()
                    if spec["valve"] == valve
                }
                for valve in VALVE_IDS
            }

        if "ERROR-configuration" in values:
            errors = values["ERROR-configuration"]
            if not isinstance(errors, dict):
                raise ValueError("ERROR-configuration must be a JSON object")
            allowed = {
                "none", "normal",
                "stays_open", "stay_open", "stays-open", "stay-open", "stuck_open",
                "stays_closed", "stay_closed", "stay_close", "stays-closed", "stay-closed",
                "stuck_closed",
            }
            if any(
                relay not in self._relay_specs
                or not isinstance(defect, str)
                or defect.strip().lower().replace(" ", "_") not in allowed
                for relay, defect in errors.items()
            ):
                raise ValueError(
                    "ERROR-configuration values must name relays and use "
                    "none, stays_open, or stays_closed"
                )
            self._error_configuration = dict(errors)

        node_configuration = self._node_configuration_payload
        for valve in VALVE_IDS:
            object_id = self._device_ids[valve]
            if not self._created:
                self.qmp.execute(
                    "object-add",
                    {"qom-type": DEVICE_TYPE, "id": object_id},
                )
            hall, hall_spec = next(
                (name, spec)
                for name, spec in self.config["hall_sensors"].items()
                if spec["valve"] == valve
            )
            port, pin = _gpio_pin(hall_spec["gpio"])
            self.qmp.set_property(f"/objects/{object_id}", "valve-id", valve)
            self.qmp.set_property(
                f"/objects/{object_id}", "node-configuration", node_configuration
            )
            self.qmp.set_property(f"/objects/{object_id}", "hall-port", port)
            self.qmp.set_property(f"/objects/{object_id}", "hall-pin", pin)
            relay_ids = {
                direction: next(
                    key for key, spec in self._relay_specs.items()
                    if spec["valve"] == valve and spec["direction"] == direction
                )
                for direction in ("open", "close")
            }
            self.qmp.set_property(
                f"/objects/{object_id}", "open-relay-id", relay_ids["open"]
            )
            self.qmp.set_property(
                f"/objects/{object_id}", "close-relay-id", relay_ids["close"]
            )
            self.qmp.set_property(
                f"/objects/{object_id}",
                "ERROR-configuration",
                json.dumps(self._error_configuration),
            )
            if not self._created:
                self.qmp.set_property(
                    f"/objects/{object_id}",
                    "current-degree",
                    self.config["valves"][valve]["initial_degree"],
                )
            self.qmp.set_property(
                f"/objects/{object_id}",
                "travel-time-ms-per-90",
                self.config["travel_time_ms_per_90_degrees"],
            )
            self.qmp.set_property(
                f"/objects/{object_id}",
                "hall-tolerance-degrees",
                hall_spec["activation_tolerance_degrees"],
            )
            self.qmp.set_property(
                f"/objects/{object_id}",
                "hall-field-high",
                hall_spec["field_level"].lower() == "high",
            )
            self.qmp.set_property(
                f"/objects/{object_id}", "power-enabled", self.power_enabled
            )
            positions = self.config["valves"][valve]["magnet_positions_degree"]
            self.qmp.set_property(
                f"/objects/{object_id}", "magnet-count", len(positions)
            )
            for index in range(4):
                self.qmp.set_property(
                    f"/objects/{object_id}",
                    f"magnet-position-{index}",
                    positions[index] if index < len(positions) else 0.0,
                )
        self._created = True

    def set_angle(self, valve: str, degree: float) -> None:
        if valve not in self._device_ids:
            raise ValueError(f"unknown valve {valve!r}")
        self._set(valve, "current-degree", float(degree))

    def tick(self, now: float | None = None) -> dict[str, float]:
        del now
        port_outputs = {
            port: int(self.qmp.get_property(f"/machine/soc/gpio{port}", "output-state"))
            for port, _bit in self._relay_pins.values()
        }
        for valve in VALVE_IDS:
            relay_indexes = self._relay_by_valve[valve]
            for direction, prop in (("open", "relay-open"), ("close", "relay-close")):
                output_index = relay_indexes[direction]
                port, bit = self._relay_pins[output_index]
                self._set(valve, prop, bool(port_outputs[port] & (1 << bit)))
        return self.angles
