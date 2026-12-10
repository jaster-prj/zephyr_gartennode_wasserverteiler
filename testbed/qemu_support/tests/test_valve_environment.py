import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "testbed/qemu_support"))
from valve_environment import QemuEnvironmentAdapter, load_profile  # noqa: E402


class FakeQMP:
    def __init__(self):
        self.objects = {}
        self.calls = []
        self.outputs = 0

    def execute(self, command, arguments):
        self.calls.append((command, arguments))
        if command == "object-add":
            self.objects[arguments["id"]] = {}

    def set_property(self, path, prop, value):
        self.calls.append(("qom-set", path, prop, value))
        object_id = path.rsplit("/", 1)[-1]
        self.objects.setdefault(object_id, {})[prop] = value

    def get_property(self, path, prop):
        self.calls.append(("qom-get", path, prop))
        if prop == "output-state":
            return self.outputs
        object_id = path.rsplit("/", 1)[-1]
        return self.objects.get(object_id, {}).get(prop, 0)


class QemuEnvironmentAdapterTests(unittest.TestCase):
    def setUp(self):
        self.qmp = FakeQMP()
        self.environment = QemuEnvironmentAdapter(self.qmp, load_profile())

    def test_creates_two_independent_valve_devices_with_multiple_magnets(self):
        adds = [
            call[1] for call in self.qmp.calls
            if len(call) == 2 and call[0] == "object-add"
        ]
        self.assertEqual(
            adds,
            [
                {"qom-type": "gartennode-wasserverteiler-valve",
                 "id": "wasserverteiler_home_supply"},
                {"qom-type": "gartennode-wasserverteiler-valve",
                 "id": "wasserverteiler_cistern_supply"},
            ],
        )
        self.assertEqual(
            self.qmp.objects["wasserverteiler_home_supply"]["magnet-position-0"],
            180,
        )
        self.assertEqual(
            self.qmp.objects["wasserverteiler_home_supply"]["magnet-position-1"],
            0,
        )
        self.assertEqual(
            self.qmp.objects["wasserverteiler_cistern_supply"]["magnet-position-0"],
            180,
        )
        self.assertEqual(
            self.qmp.objects["wasserverteiler_cistern_supply"]["magnet-position-1"],
            0,
        )

    def test_forwards_all_relay_outputs_to_the_correct_valve_inputs(self):
        self.qmp.outputs = (1 << 2) | (1 << 3)
        self.environment.tick()
        device_sets = [
            (call[1].rsplit("/", 1)[-1], call[2], call[3])
            for call in self.qmp.calls
            if len(call) == 4
            and call[0] == "qom-set"
            and call[2] in ("relay-open", "relay-close")
        ]
        self.assertEqual(
            device_sets,
            [
                ("wasserverteiler_home_supply", "relay-open", True),
                ("wasserverteiler_home_supply", "relay-close", False),
                ("wasserverteiler_cistern_supply", "relay-open", False),
                ("wasserverteiler_cistern_supply", "relay-close", True),
            ],
        )

    def test_node_configuration_and_error_configuration_reach_both_devices(self):
        node_configuration = {"travel_time_ms_per_90_degrees": 9000}
        self.environment.configure(node_configuration)
        error_configuration = {
            "relay1": "stays_open",
            "relay2": "stays_closed",
            "relay3": "none",
            "relay4": "stays_open",
        }
        self.environment.set_error_configuration(error_configuration)
        encoded_node = json.dumps(node_configuration)
        encoded_errors = json.dumps(error_configuration)
        for object_id in (
            "wasserverteiler_home_supply",
            "wasserverteiler_cistern_supply",
        ):
            props = self.qmp.objects[object_id]
            self.assertEqual(props["node-configuration"], encoded_node)
            self.assertEqual(props["ERROR-configuration"], encoded_errors)
        self.assertEqual(
            self.qmp.objects["wasserverteiler_home_supply"]["travel-time-ms-per-90"],
            9000,
        )

    def test_angle_power_and_hall_geometry_are_forwarded_to_device(self):
        self.environment.set_angle("home_supply", 79)
        self.environment.set_power(False)
        self.environment.configure({
            "magnets_degree": {
                "home_supply": [90],
                "cistern_supply": [180],
            },
        })
        props = self.qmp.objects["wasserverteiler_home_supply"]
        self.assertEqual(props["current-degree"], 79.0)
        self.assertIs(props["power-enabled"], False)
        self.assertEqual(props["magnet-count"], 1)
        self.assertEqual(props["magnet-position-0"], 90)
        self.assertNotIn("hall-override", props)
        self.assertNotIn("hall-override-enabled", props)

    def test_hall_mapping_is_applied_before_field_polarity(self):
        self.environment.configure({
            "hall_mapping": [1, 0],
            "hall_field_level": ["high", "low"],
        })
        self.assertIs(
            self.qmp.objects["wasserverteiler_home_supply"]["hall-field-high"],
            True,
        )
        self.assertIs(
            self.qmp.objects["wasserverteiler_cistern_supply"]["hall-field-high"],
            False,
        )

    def test_configuration_update_does_not_reset_live_valve_position(self):
        self.environment.set_angle("home_supply", 359)
        self.environment.configure({"hall_tolerance_degrees": 12})
        self.assertEqual(
            self.qmp.objects["wasserverteiler_home_supply"]["current-degree"],
            359.0,
        )

    def test_error_configuration_in_node_configuration_reaches_devices(self):
        errors = {"relay1": "stays_open"}
        self.environment.configure({"ERROR-configuration": errors})
        for object_id in (
            "wasserverteiler_home_supply",
            "wasserverteiler_cistern_supply",
        ):
            self.assertEqual(
                json.loads(self.qmp.objects[object_id]["ERROR-configuration"]),
                errors,
            )


if __name__ == "__main__":
    unittest.main()
