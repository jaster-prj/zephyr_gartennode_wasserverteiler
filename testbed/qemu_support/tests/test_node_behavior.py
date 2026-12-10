import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "testbed"))
from node_behavior import ValveBehavior, load_profile  # noqa: E402


class ValveBehaviorTests(unittest.TestCase):
    def setUp(self):
        self.profile = load_profile()
        self.behavior = ValveBehavior(json.loads(json.dumps(self.profile)), now=0.0)

    def test_angles_are_normalized_to_half_open_circle(self):
        self.behavior.set_angle("home_supply", 360.0)
        self.assertEqual(self.behavior.angles["home_supply"], 0.0)
        self.assertEqual(ValveBehavior.normalize_angle(359.0 + 1.0), 0.0)
        self.behavior.set_angle("home_supply", -1.0)
        self.assertEqual(self.behavior.angles["home_supply"], 359.0)

    def test_close_relay_wraps_359_plus_one_degree_to_zero(self):
        self.behavior.set_angle("home_supply", 359.0)
        # Default relay1 is home_supply/close and needs one degree of travel.
        self.behavior.update([1, 0, 0, 0], True, now=0.0)
        angles, _ = self.behavior.update(
            [1, 0, 0, 0], True, now=17.0 / 90.0
        )
        self.assertEqual(angles["home_supply"], 0.0)

    def test_close_relay_also_rotates_in_positive_direction(self):
        self.behavior.set_angle("home_supply", 90.0)
        self.behavior.update([1, 0, 0, 0], True, now=0.0)
        angles, _ = self.behavior.update(
            [1, 0, 0, 0], True, now=17.0 / 2.0
        )
        self.assertEqual(angles["home_supply"], 135.0)

    def test_both_relays_actuated_rotate_continuously_forward(self):
        self.behavior.set_angle("home_supply", 0.0)
        self.behavior.update([1, 1, 0, 0], True, now=0.0)
        angles, _ = self.behavior.update([1, 1, 0, 0], True, now=17.0)
        self.assertEqual(angles["home_supply"], 90.0)
        angles, _ = self.behavior.update([1, 1, 0, 0], True, now=34.0)
        self.assertEqual(angles["home_supply"], 180.0)
        angles, _ = self.behavior.update([1, 1, 0, 0], True, now=68.0)
        self.assertEqual(angles["home_supply"], 0.0)

    def test_valve_moves_during_single_on_off_native_gpio_pulse(self):
        # Native-sim emits a snapshot when each GPIO changes, not periodic
        # snapshots while the valve relay remains energized.
        self.behavior.set_angle("home_supply", 0.0)
        self.behavior.update([0, 1, 0, 0], True, now=0.0)
        angles, _ = self.behavior.update([0, 0, 0, 0], True, now=20.0)
        self.assertEqual(angles["home_supply"], 90.0)

    def test_partial_position_is_held_until_same_relay_is_reactivated(self):
        self.behavior.set_angle("home_supply", 0.0)
        self.behavior.update([0, 1, 0, 0], True, now=0.0)
        partial_time = 40.0 * 17.0 / 90.0
        angles, _ = self.behavior.update(
            [0, 0, 0, 0], True, now=partial_time
        )
        self.assertAlmostEqual(angles["home_supply"], 40.0, places=5)

        # A stopped rotor holds its exact position; another valve's relay
        # cannot move it.
        angles, _ = self.behavior.update(
            [0, 0, 0, 1], True, now=partial_time + 5.0
        )
        self.assertAlmostEqual(angles["home_supply"], 40.0, places=5)
        # The opening relay resumes toward 90 degrees from the partial angle.
        resume_time = partial_time + 5.0
        self.behavior.update([0, 1, 0, 1], True, now=resume_time)
        angles, _ = self.behavior.update(
            [0, 1, 0, 1], True, now=resume_time + 50.0 * 17.0 / 90.0
        )
        self.assertAlmostEqual(angles["home_supply"], 90.0)
        self.assertGreater(angles["cistern_supply"], 0.0)

    def test_opening_relay_does_not_move_valve_at_90_degree_endpoint(self):
        self.behavior.set_angle("home_supply", 90.0)
        self.behavior.update([0, 1, 0, 0], True, now=0.0)
        angles, _ = self.behavior.update(
            [0, 1, 0, 0], True, now=100.0
        )
        self.assertEqual(angles["home_supply"], 90.0)

    def test_power_loss_holds_partial_angle(self):
        self.behavior.set_angle("home_supply", 0.0)
        self.behavior.update([0, 1, 0, 0], True, now=0.0)
        partial_time = 40.0 * 17.0 / 90.0
        angles, _ = self.behavior.update(
            [0, 1, 0, 0], False, now=partial_time
        )
        self.assertAlmostEqual(angles["home_supply"], 40.0, places=5)
        angles, _ = self.behavior.update(
            [0, 1, 0, 0], False, now=partial_time + 20.0
        )
        self.assertAlmostEqual(angles["home_supply"], 40.0, places=5)

    def test_hall_field_is_inclusive_of_configured_tolerance(self):
        self.behavior.set_angle("home_supply", 10.0)
        self.assertFalse(self.behavior.hall_levels["hall1"])
        self.behavior.set_angle("home_supply", 10.1)
        self.assertTrue(self.behavior.hall_levels["hall1"])
        self.behavior.set_angle("home_supply", 350.0)
        self.assertFalse(self.behavior.hall_levels["hall1"])

    def test_hall_state_changes_during_a_sustained_relay_command(self):
        self.behavior.set_angle("home_supply", 100.0)
        _, halls = self.behavior.update([1, 0, 0, 0], True, now=0.0)
        self.assertTrue(halls["hall1"])
        angles, halls = self.behavior.update([1, 0, 0, 0], True, now=16.0)
        self.assertEqual(angles["home_supply"], 180.0)
        self.assertFalse(halls["hall1"])

    def test_hall_mapping_is_applied_before_polarity(self):
        self.behavior.configure({
            "hall_mapping": [1, 0],
            "hall_field_level": ["high", "low"],
        })
        self.assertEqual(
            self.behavior.config["hall_sensors"]["hall2"]["valve"],
            "home_supply",
        )
        self.assertEqual(
            self.behavior.config["hall_sensors"]["hall2"]["field_level"],
            "high",
        )
        self.assertEqual(
            self.behavior.config["hall_sensors"]["hall1"]["valve"],
            "cistern_supply",
        )
        self.assertEqual(
            self.behavior.config["hall_sensors"]["hall1"]["field_level"],
            "low",
        )

    def test_relay_defects_override_the_same_mapped_inputs_as_qemu(self):
        self.behavior.set_error_configuration({
            "relay1": "stays_open",
            "relay2": "stays_closed",
        })
        self.assertEqual(
            self.behavior.effective_relay_levels([1, 0, 0, 0]),
            (False, True, False, False),
        )
        self.behavior.update([1, 0, 0, 0], True, now=0.0)
        self.assertEqual(
            self.behavior.effective_relay_states["home_supply"],
            {"open": True, "close": False},
        )

    def test_error_configuration_is_accepted_in_node_configuration(self):
        self.behavior.configure({
            "ERROR-configuration": {"relay4": "stays_open"},
        })
        self.assertEqual(
            self.behavior.effective_relay_levels([0, 0, 0, 1]),
            (False, False, False, False),
        )

    def test_user_facing_relay_error_names_are_supported(self):
        self.behavior.set_error_configuration({
            "relay1": "Stay OPEN",
            "relay2": "Stay CLOSE",
            "relay3": "Normal",
        })
        self.assertEqual(
            self.behavior.effective_relay_levels([1, 0, 1, 0]),
            (False, True, True, False),
        )

    def test_stays_closed_contact_actuates_without_gpio_command(self):
        self.behavior.set_angle("home_supply", 0.0)
        self.behavior.set_error_configuration({"relay2": "stays_closed"})
        self.behavior.update([0, 0, 0, 0], True, now=0.0)
        angles, _ = self.behavior.update(
            [0, 0, 0, 0], True, now=17.0 / 2.0
        )
        self.assertEqual(angles["home_supply"], 45.0)

    def test_stays_open_contact_blocks_gpio_command(self):
        self.behavior.set_angle("home_supply", 0.0)
        self.behavior.set_error_configuration({"relay2": "stays_open"})
        angles, _ = self.behavior.update([0, 1, 0, 0], True, now=1.0)
        self.assertEqual(angles["home_supply"], 0.0)


if __name__ == "__main__":
    unittest.main()
