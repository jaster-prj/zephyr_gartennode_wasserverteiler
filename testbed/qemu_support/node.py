"""CANopen and physical-interface abstraction for a running Wasserverteiler."""

from __future__ import annotations

import socket
import time
from typing import Any

from udp_can_protocol import CanFrame, decode, encode
from valve_environment import QemuEnvironmentAdapter


class WasserverteilerNode:
    def __init__(self, can_peer: socket.socket, local_port: int, qmp: Any,
                 node_id: int = 14,
                 node_configuration: dict[str, Any] | None = None,
                 error_configuration: dict[str, Any] | None = None):
        self.can_peer = can_peer
        self.local_port = local_port
        self.qmp = qmp
        self.node_id = node_id
        self.environment = QemuEnvironmentAdapter(
            qmp,
            power_enabled=None,
            error_configuration=error_configuration,
        )
        if node_configuration:
            self.environment.configure(node_configuration)
        self.environment.tick()
        self.set_touch(False)

    def download(self, index: int, subindex: int, value: int, size: int = 1) -> None:
        command = {1: 0x2F, 2: 0x2B, 4: 0x23}[size]
        request = bytes((command,)) + index.to_bytes(2, "little") + bytes((subindex,))
        self._exchange(index, subindex, request + value.to_bytes(size, "little"))

    def upload(self, index: int, subindex: int = 0) -> int:
        request = b"\x40" + index.to_bytes(2, "little") + bytes((subindex,))
        response = self._exchange(index, subindex, request, upload=True)
        size = 4 - ((response[0] >> 2) & 3) if response[0] & 1 else 4
        return int.from_bytes(response[4:4 + size], "little")

    def wait_value(self, index: int, subindex: int, expected: int,
                   timeout: float = 5) -> int:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            value = self.upload(index, subindex)
            if value == expected:
                return value
        raise AssertionError(
            f"CANopen {index:04x}:{subindex:02x} did not reach {expected}; "
            f"last={value}"
        )

    def wait_relay(self, mask: int, energized: bool, timeout: float = 5) -> int:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.environment.tick()
            state = int(self.qmp.get_property("/machine/soc/gpioa", "output-state"))
            if bool(state & mask) == energized:
                return state
            time.sleep(0.01)
        raise AssertionError(f"relay GPIOA mask 0x{mask:04x} did not become {energized}")

    def relay_output(self) -> int:
        self.environment.tick()
        return int(self.qmp.get_property("/machine/soc/gpioa", "output-state"))

    def set_valve_angle(self, valve: str, degree: float) -> None:
        self.environment.set_angle(valve, degree)

    def set_error_configuration(self, values: dict[str, Any]) -> None:
        self.environment.set_error_configuration(values)

    def set_touch(self, pressed: bool) -> None:
        value = (1 << 1) if pressed else 0
        self.qmp.set_property("/machine/soc/gpiob", "input-state", value)

    def gpio_input_register(self, port: str = "a") -> int:
        return int(
            self.qmp.get_property(f"/machine/soc/gpio{port.lower()}", "input-register")
        )

    def reset_node(self) -> None:
        packet = encode(CanFrame(0, 2, 0, bytes((0x81, self.node_id))))
        self.can_peer.sendto(packet, ("127.0.0.1", self.local_port))

    def wait_bootup(self, timeout: float = 25) -> CanFrame:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                frame = decode(self.can_peer.recvfrom(128)[0])
            except socket.timeout:
                continue
            if frame.can_id == 0x700 + self.node_id and frame.data == b"\0":
                return frame
        raise AssertionError(f"CANopen boot-up not observed for node {self.node_id}")

    def _exchange(self, index: int, subindex: int, request: bytes,
                  upload: bool = False) -> bytes:
        packet = encode(
            CanFrame(0x600 + self.node_id, 8, 0, request.ljust(8, b"\0"))
        )
        deadline = time.monotonic() + 5
        retry_at = time.monotonic() + 1
        # Send once per SDO transaction. Unrelated CAN traffic (heartbeat,
        # TPDO, etc.) must not cause another request to be injected; doing so
        # can flood the emulated CAN bus and leave duplicate SDO responses
        # queued ahead of the next transaction.
        self.can_peer.sendto(packet, ("127.0.0.1", self.local_port))
        while time.monotonic() < deadline:
            self.environment.tick()
            try:
                frame = decode(self.can_peer.recvfrom(128)[0])
            except socket.timeout:
                # UDP is local to the test host, but allow a bounded retry in
                # case a datagram is lost. Never retry just because unrelated
                # CAN traffic arrived.
                if time.monotonic() >= retry_at:
                    self.can_peer.sendto(packet, ("127.0.0.1", self.local_port))
                    retry_at = time.monotonic() + 1
                continue
            if frame.can_id != 0x580 + self.node_id or frame.dlc != 8:
                continue
            if frame.data[1:4] != index.to_bytes(2, "little") + bytes((subindex,)):
                continue
            if frame.data[0] == 0x80:
                abort = int.from_bytes(frame.data[4:8], "little")
                raise AssertionError(
                    f"SDO abort 0x{abort:08x} at {index:04x}:{subindex:02x}"
                )
            if upload and frame.data[0] & 0xE0 == 0x40:
                return frame.data
            if not upload and frame.data[0] == 0x60:
                return frame.data
        raise AssertionError(f"SDO timeout at {index:04x}:{subindex:02x}")
