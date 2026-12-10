"""Standalone production Wasserverteiler tests using the GartenNode QEMU."""

import os
from contextlib import contextmanager
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
QEMU_REPO = ROOT.parent / "zephyr_gartennode_qemu"
sys.path.insert(0, str(QEMU_REPO / "tools"))
sys.path.insert(0, str(ROOT / "testbed/qemu_support"))
from qmp_client import QMPClient  # noqa: E402
from udp_can_protocol import decode  # noqa: E402
from node import WasserverteilerNode  # noqa: E402

QEMU = Path(os.environ.get("QEMU_SYSTEM_ARM", QEMU_REPO / "build/qemu-system-arm"))
FIRMWARE = os.environ.get("GARTENNODE_FIRMWARE")
NODE_ID = int(os.environ.get("GARTENNODE_NODE_ID", "14"), 0)
BOOT_VECTOR_OFFSET = os.environ.get("GARTENNODE_BOOT_VECTOR_OFFSET", "0x10400")


class ProductionWasserverteilerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not FIRMWARE or not Path(FIRMWARE).is_file():
            raise unittest.SkipTest("set GARTENNODE_FIRMWARE to a Wasserverteiler ELF")
        if not QEMU.is_file():
            raise unittest.SkipTest(f"QEMU binary not found: {QEMU}")

    @contextmanager
    def _running_firmware(self):
        with tempfile.TemporaryDirectory(prefix="wasserverteiler-prod-", dir="/tmp") as temp:
            flash = Path(temp) / "w25q128.img"
            flash.write_bytes(b"\xff" * (16 * 1024 * 1024))
            qmp_path = Path(temp) / "qmp.sock"

            can_peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            can_peer.bind(("127.0.0.1", 0))
            can_peer.settimeout(0.1)
            probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            probe.bind(("127.0.0.1", 0))
            local_port = probe.getsockname()[1]
            probe.close()

            qemu = subprocess.Popen(
                [
                    str(QEMU), "-M",
                    f"gartennode,canbus=bus0,boot-vector-offset={BOOT_VECTOR_OFFSET}",
                    "-object", "can-bus,id=bus0",
                    "-object",
                    f"can-host-udp,id=udp0,canbus=bus0,host=127.0.0.1,"
                    f"port={can_peer.getsockname()[1]},local-port={local_port}",
                    "-drive", f"if=pflash,index=0,format=raw,file={flash}",
                    "-kernel", FIRMWARE, "-nographic",
                    "-monitor", "none",
                    "-qmp", f"unix:{qmp_path},server=on,wait=off",
                    "-S", "-icount", "shift=0,sleep=off",
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
            )
            qmp = None
            try:
                deadline = time.monotonic() + 5
                while not qmp_path.exists() and time.monotonic() < deadline:
                    if qemu.poll() is not None:
                        self.fail(f"QEMU exited: {qemu.stderr.read().decode(errors='replace')}")
                    time.sleep(0.01)
                self.assertTrue(qmp_path.exists(), "QMP socket did not appear")
                qmp = QMPClient(str(qmp_path))
                qmp.execute("cont")
                node = WasserverteilerNode(can_peer, local_port, qmp, NODE_ID)
                node.wait_bootup()
                yield node
            finally:
                if qmp is not None:
                    qmp.close()
                qemu.terminate()
                try:
                    qemu.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    qemu.kill()
                    qemu.wait()
                qemu.stderr.close()
                can_peer.close()

    def test_sensor_inputs_report_through_canopen(self):
        """Valve angles and magnet geometry drive both Hall inputs."""
        with self._running_firmware() as node:
            node.download(0x2102, 0, 1)
            node.set_valve_angle("home_supply", 270)
            node.set_valve_angle("cistern_supply", 0)
            self.assertEqual(
                node.gpio_input_register("a") & 0xC0,
                1 << 6,
            )
            node.wait_value(0x2104, 1, 1)
            node.wait_value(0x2104, 2, 0)

            node.set_valve_angle("home_supply", 0)
            node.wait_value(0x2104, 1, 0)
            node.wait_value(0x2104, 2, 0)

            node.set_valve_angle("cistern_supply", 90)
            node.wait_value(0x2104, 2, 1)

            node.set_valve_angle("home_supply", 90)
            node.wait_value(0x2104, 1, 1)
            node.wait_value(0x2104, 2, 1)

            node.set_valve_angle("cistern_supply", 180)
            node.wait_value(0x2104, 2, 0)

    def test_node_environment_maps_valve_angle_to_qemu_hall_and_canopen(self):
        """Node mechanics drive QEMU Hall GPIO; firmware reports it via CANopen."""
        with self._running_firmware() as node:
            node.download(0x2102, 0, 1)
            # At the configured home-supply magnet angle the active-low Hall
            # input is grounded, and the production firmware reports 0.
            node.set_valve_angle("home_supply", 0)
            node.wait_value(0x2104, 1, 0)

            # Eleven degrees outside the configured field, the node layer
            # drives the GPIO high; the CANopen input follows it.
            node.set_valve_angle("home_supply", 11)
            node.wait_value(0x2104, 1, 1)

    def test_valve_command_drives_mapped_relay(self):
        """A production valve-open command starts the mapped relay output."""
        with self._running_firmware() as node:
            # Default Hall mapping: sensor 1 low validates valve 0 closed.
            node.download(0x2102, 0, 1)
            node.set_valve_angle("home_supply", 0)
            node.wait_value(0x2108, 1, 0)
            # Default valve 0 open mapping is relay 2 (GPIOA pin 2).
            node.download(0x2109, 1, 1)
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                outputs = node.relay_output()
                if outputs & (1 << 2):
                    return
                time.sleep(0.02)
            self.fail("valve command did not activate relay 2 / GPIOA.2")

    def test_touch_input_toggles_valve(self):
        """A rising touch input toggles valve 0 and activates its relay."""
        with self._running_firmware() as node:
            node.download(0x2112, 0, 1)
            node.set_touch(False)
            time.sleep(0.6)  # let the touch thread sample its initial low state
            node.set_touch(True)
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                outputs = node.relay_output()
                if outputs & (1 << 2):
                    return
                time.sleep(0.02)
            self.fail("touch input did not toggle valve 0 / activate relay 1")

    def test_sensor_startup_directly_validates_unknown_valve_from_closed_hall(self):
        """A grounded Hall input sets closed directly, without valve homing."""
        with self._running_firmware() as node:
            node.wait_value(0x2108, 1, 0xFF)
            node.download(0x2102, 0, 1)
            node.set_valve_angle("home_supply", 0)
            node.wait_value(0x2104, 1, 0)
            node.wait_value(0x2108, 1, 0)
            # A grounded Hall sensor establishes the endpoint directly; it
            # must not start a relay-driven homing/calibration movement.
            outputs = node.relay_output()
            relay_mask = sum(1 << pin for pin in range(1, 5))
            self.assertEqual(outputs & relay_mask, 0)

    def test_valve_position_can_be_explicitly_reset_to_unknown(self):
        """A client can write 0xFF to invalidate the retained RAM position."""
        with self._running_firmware() as node:
            node.download(0x2102, 0, 1)
            node.set_valve_angle("home_supply", 0)
            node.wait_value(0x2108, 1, 0)
            node.download(0x2108, 1, 0xFF)
            node.wait_value(0x2108, 1, 0xFF)

    def test_canopen_node_restart_preserves_ram_valve_position(self):
        """A CANopen node reset does not discard the known RAM position."""
        with self._running_firmware() as node:
            node.download(0x2102, 0, 1)
            node.set_valve_angle("home_supply", 0)
            node.wait_value(0x2108, 1, 0)
            node.download(0x2102, 0, 0)
            node.reset_node()
            node.wait_value(0x2108, 1, 0, timeout=15)

    def test_sensor_mapping_can_validate_open_from_hall_state(self):
        """OD mapping associates sensor 1 high with valve 0 open."""
        with self._running_firmware() as node:
            # mapping bits: valve index in [2:2], Hall state in bit 1,
            # resulting valve position in bit 0; 0b11 means high => open.
            node.download(0x2105, 1, 0b11)
            node.download(0x2102, 0, 1)
            node.set_valve_angle("home_supply", 90)
            node.wait_value(0x2104, 1, 1)
            node.wait_value(0x2108, 1, 1)

    def test_relays_can_be_manually_switched_on_and_off(self):
        """0x2107 relay commands directly drive each production relay."""
        with self._running_firmware() as node:
            for relay in range(4):
                pin = relay + 1  # relay1..4 are GPIOA.1..GPIOA.4
                node.download(0x2107, relay + 1, 1)
                node.wait_relay(1 << pin, True)
                node.wait_value(0x2106, relay + 1, 1)
                node.download(0x2107, relay + 1, 0)
                node.wait_relay(1 << pin, False)
                node.wait_value(0x2106, relay + 1, 0)

    def test_failed_open_keeps_hall_validated_closed_state(self):
        """With Hall measurement enabled, a failed open leaves state closed."""
        with self._running_firmware() as node:
            node.download(0x2110, 0, 200, 4)
            node.download(0x2102, 0, 1)
            node.set_valve_angle("home_supply", 0)
            node.wait_value(0x2108, 1, 0)
            node.download(0x2109, 1, 1)
            # The relay output is energized, but the Hall sensor remains at
            # its closed-position level to represent a failed actuator.
            node.wait_relay(1 << 2, True)
            node.wait_relay(1 << 2, False, timeout=3)
            node.wait_value(0x2108, 1, 0)

    def test_failed_open_without_sensor_measurement_assumes_open(self):
        """Without Hall feedback, valve completion assumes the requested state."""
        with self._running_firmware() as node:
            node.download(0x2110, 0, 100, 4)
            # Unknown position invokes close-then-open homing before the
            # requested open motion. No Hall input is measured.
            node.download(0x2109, 1, 1)
            node.wait_value(0x2108, 1, 1, timeout=5)

    def test_failed_close_keeps_open_state_with_sensor_measurement(self):
        """A failed close cannot replace the last Hall-validated open state."""
        with self._running_firmware() as node:
            node.download(0x2110, 0, 100, 4)
            # Establish the open state without sensor feedback, then enable
            # Hall feedback and hold the Hall input high (magnet absent).
            node.download(0x2109, 1, 1)
            node.wait_value(0x2108, 1, 1, timeout=5)
            node.set_valve_angle("home_supply", 90)
            node.download(0x2102, 0, 1)
            node.wait_value(0x2104, 1, 1)
            node.download(0x2109, 1, 0)
            # Hall remains high despite the closing relay being commanded.
            node.wait_value(0x2108, 1, 1, timeout=5)

    def test_failed_close_without_sensor_measurement_assumes_closed(self):
        """Without Hall feedback, a failed close is indistinguishable from success."""
        with self._running_firmware() as node:
            node.download(0x2110, 0, 100, 4)
            node.download(0x2109, 1, 1)
            node.wait_value(0x2108, 1, 1, timeout=5)
            node.download(0x2109, 1, 0)
            node.wait_value(0x2108, 1, 0, timeout=5)

    def test_default_valve_routine_uses_twenty_second_relay_hold(self):
        """The production routine uses a 20-second relay hold and completes."""
        with self._running_firmware() as node:
            node.download(0x2102, 0, 1)
            node.set_valve_angle("home_supply", 0)
            node.wait_value(0x2108, 1, 0)
            self.assertEqual(node.upload(0x2110, 0), 20000)
            # Use the known closed starting position, then disable feedback so
            # completion follows the requested state (the actuator is not
            # mechanically coupled to Hall GPIOs in the production QEMU model).
            node.download(0x2102, 0, 0)

            node.download(0x2109, 1, 1)
            node.wait_relay(1 << 2, True)
            # icount runs guest time faster than host wall time; verify eventual
            # de-energization, and assert the production 20,000 ms setting above.
            node.wait_relay(1 << 2, False, timeout=35)
            node.wait_value(0x2108, 1, 1)

if __name__ == "__main__":
    unittest.main()
