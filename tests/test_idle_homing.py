"""Test idle homing behavior with virtual time simulation."""

import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from mechanical_control.config import load_system_config
from mechanical_control.motion import ScreenMotion


class IdleHomingTest(unittest.TestCase):
    """Test idle homing state detection, 4-second return-to-center, and re-entry."""

    def setUp(self):
        self.config = load_system_config(ROOT / "screen_config.json")
        self.screen = self.config["screens"][0]

    def test_idle_basic_detection(self):
        """Person entering within 60cm and exiting beyond 75cm (with median filter)."""
        motion = ScreenMotion(
            self.screen,
            self.config["distance_control"],
            self.config["voice_control"],
            {"arm_big": 90.0, "arm_small": 90.0, "gripper": 90.0},
            idle_config=self.config["idle_control"],
        )

        # Initially unknown presence
        self.assertFalse(motion.presence_known)

        # Observe distance within 60cm → person present (fills window)
        for i in range(5):
            motion.observe_distance(50.0, float(i), automatic=True)
        self.assertTrue(motion.presence_known)
        self.assertTrue(motion.person_present)

        # Move to 70cm → still present (below 75cm exit)
        for i in range(5, 10):
            motion.observe_distance(70.0, float(i), automatic=True)
        self.assertTrue(motion.person_present)

        # Move to 80cm repeatedly to push median over 75
        for i in range(10, 15):
            motion.observe_distance(80.0, float(i), automatic=True)
        self.assertFalse(motion.person_present)

    def test_idle_return_to_center_after_4_seconds(self):
        """After person exits, all axes return to 90° after 4 seconds."""
        motion = ScreenMotion(
            self.screen,
            self.config["distance_control"],
            self.config["voice_control"],
            {"arm_big": 90.0, "arm_small": 90.0, "gripper": 90.0},
            idle_config=self.config["idle_control"],
        )

        idle_config = self.config["idle_control"]
        return_after = float(idle_config["return_after_seconds"])

        # Set non-center targets
        motion.set_axis_target("yaw", 102.0)
        motion.set_axis_target("depth", 75.0)
        motion.set_axis_target("tilt", 98.0)
        self.assertEqual(motion.target["yaw"], 102.0)

        # Person exits at t=1.0 (fill window with far distances)
        for i in range(5):
            motion.observe_distance(80.0, 1.0 + float(i) * 0.01, automatic=True)
        self.assertFalse(motion.person_present)
        self.assertEqual(motion.last_interaction_time, 1.0)

        # At t < 1.0 + 4.0 seconds, should NOT return to center yet
        should_trigger = motion.update_idle(1.0 + return_after - 0.5, automatic=True)
        self.assertFalse(should_trigger)
        self.assertEqual(motion.target["yaw"], 102.0)
        self.assertEqual(motion.target["depth"], 75.0)
        self.assertEqual(motion.target["tilt"], 98.0)

        # At t >= 1.0 + 4.0 seconds, SHOULD return to center
        should_trigger = motion.update_idle(1.0 + return_after + 0.1, automatic=True)
        self.assertTrue(should_trigger)
        self.assertTrue(motion.idle_active)
        self.assertEqual(motion.target["yaw"], 90.0)
        self.assertEqual(motion.target["depth"], 90.0)
        self.assertEqual(motion.target["tilt"], 90.0)

    def test_idle_automatic_flag_required(self):
        """Idle homing only triggers when automatic=True."""
        motion = ScreenMotion(
            self.screen,
            self.config["distance_control"],
            self.config["voice_control"],
            {"arm_big": 90.0, "arm_small": 90.0, "gripper": 90.0},
            idle_config=self.config["idle_control"],
        )

        idle_config = self.config["idle_control"]
        return_after = float(idle_config["return_after_seconds"])

        motion.set_axis_target("yaw", 102.0)
        for i in range(5):
            motion.observe_distance(80.0, 1.0 + float(i) * 0.01, automatic=True)

        # With automatic=False, should NOT trigger
        should_trigger = motion.update_idle(1.0 + return_after + 1.0, automatic=False)
        self.assertFalse(should_trigger)
        self.assertEqual(motion.target["yaw"], 102.0)

        # With automatic=True, SHOULD trigger
        should_trigger = motion.update_idle(1.0 + return_after + 1.0, automatic=True)
        self.assertTrue(should_trigger)
        self.assertEqual(motion.target["yaw"], 90.0)

    def test_idle_re_entry_wakes_system(self):
        """When person re-enters during idle, system wakes up."""
        motion = ScreenMotion(
            self.screen,
            self.config["distance_control"],
            self.config["voice_control"],
            {"arm_big": 90.0, "arm_small": 90.0, "gripper": 90.0},
            idle_config=self.config["idle_control"],
        )

        idle_config = self.config["idle_control"]
        return_after = float(idle_config["return_after_seconds"])

        # Person exits and system enters idle
        for i in range(5):
            motion.observe_distance(80.0, 1.0 + float(i) * 0.01, automatic=True)
        motion.update_idle(1.0 + return_after + 1.0, automatic=True)
        self.assertTrue(motion.idle_active)
        self.assertEqual(motion.target["yaw"], 90.0)

        # Person re-enters at 50cm (fill window)
        base_time = 2.0 + return_after + 1.0
        for i in range(5):
            motion.observe_distance(50.0, base_time + float(i) * 0.01, automatic=True)
        self.assertTrue(motion.person_present)
        self.assertFalse(motion.idle_active)

    def test_idle_disabled_mode(self):
        """When idle_control disabled, no auto return-to-center."""
        config = dict(self.config)
        config["idle_control"]["enabled"] = False

        motion = ScreenMotion(
            self.screen,
            config["distance_control"],
            config["voice_control"],
            {"arm_big": 90.0, "arm_small": 90.0, "gripper": 90.0},
            idle_config=config["idle_control"],
        )

        motion.set_axis_target("yaw", 102.0)
        motion.observe_distance(80.0, 1.0, automatic=True)
        motion.update_idle(10.0, automatic=True)
        
        # Should NOT return to center
        self.assertEqual(motion.target["yaw"], 102.0)

    def test_idle_no_extreme_yaw(self):
        """Yaw should never reach extreme values (135°+)."""
        motion = ScreenMotion(
            self.screen,
            self.config["distance_control"],
            self.config["voice_control"],
            {"arm_big": 90.0, "arm_small": 90.0, "gripper": 90.0},
            idle_config=self.config["idle_control"],
        )

        idle_config = self.config["idle_control"]
        return_after = float(idle_config["return_after_seconds"])

        # Simulate full cycle with repeated observations to handle median filter
        t = 1.0
        distances = [50, 25, 40, 80]  # Various distances
        
        for dist in distances:
            for _ in range(5):  # Fill window for each distance
                motion.observe_distance(float(dist), t, automatic=True)
                t += 0.01
            motion.update_idle(t, automatic=True)

            # Verify all axes stay within safe bounds
            self.assertGreaterEqual(motion.target["yaw"], 78.0)
            self.assertLessEqual(motion.target["yaw"], 102.0)
            self.assertGreaterEqual(motion.target["depth"], 75.0)
            self.assertLessEqual(motion.target["depth"], 105.0)
            self.assertGreaterEqual(motion.target["tilt"], 82.0)
            self.assertLessEqual(motion.target["tilt"], 98.0)

    def test_last_interaction_time_updated_on_presence(self):
        """last_interaction_time is updated when person_present becomes False."""
        motion = ScreenMotion(
            self.screen,
            self.config["distance_control"],
            self.config["voice_control"],
            {"arm_big": 90.0, "arm_small": 90.0, "gripper": 90.0},
            idle_config=self.config["idle_control"],
        )

        # Person enters at t=1.0 (fill window)
        for i in range(5):
            motion.observe_distance(50.0, 1.0 + float(i) * 0.001, automatic=True)
        self.assertTrue(motion.person_present)

        # Person exits starting at t=5.0 (fill window with far distance)
        # The first far observation happens at t=5.0
        motion.observe_distance(80.0, 5.0, automatic=True)
        # After first far observation, median filter still has mixed values
        # Keep adding far values until person_present becomes False
        for i in range(1, 5):
            motion.observe_distance(80.0, 5.0 + float(i), automatic=True)
        self.assertFalse(motion.person_present)
        # Get the frozen interaction time (should be close to 5.0)
        frozen_time = motion.last_interaction_time
        self.assertGreaterEqual(frozen_time, 5.0)

        # Idle check at a later time (before 4-second timeout)
        motion.update_idle(frozen_time + 2.0, automatic=True)
        # Should still be frozen
        self.assertEqual(motion.last_interaction_time, frozen_time)

    def test_multiple_idle_cycles(self):
        """System can cycle between active and idle multiple times."""
        motion = ScreenMotion(
            self.screen,
            self.config["distance_control"],
            self.config["voice_control"],
            {"arm_big": 90.0, "arm_small": 90.0, "gripper": 90.0},
            idle_config=self.config["idle_control"],
        )

        idle_config = self.config["idle_control"]
        return_after = float(idle_config["return_after_seconds"])

        # Cycle 1: Person in, then out, then idle
        t = 1.0
        for i in range(5):
            motion.observe_distance(50.0, t + float(i) * 0.001, automatic=True)
        self.assertTrue(motion.person_present)
        
        t = 2.0
        for i in range(5):
            motion.observe_distance(80.0, t + float(i) * 0.001, automatic=True)
        self.assertFalse(motion.person_present)
        
        motion.update_idle(2.0 + return_after + 1.0, automatic=True)
        self.assertTrue(motion.idle_active)

        # Cycle 2: Person re-enters
        t = 3.0 + return_after + 1.0
        for i in range(5):
            motion.observe_distance(50.0, t + float(i) * 0.001, automatic=True)
        self.assertTrue(motion.person_present)
        self.assertFalse(motion.idle_active)

        # Cycle 2: Person exits again
        t = 4.0 + return_after + 1.0
        for i in range(5):
            motion.observe_distance(80.0, t + float(i) * 0.001, automatic=True)
        self.assertFalse(motion.person_present)

        # Cycle 2: Idle again
        motion.update_idle(4.0 + return_after + 2.0 + return_after + 1.0, automatic=True)
        self.assertTrue(motion.idle_active)


if __name__ == "__main__":
    unittest.main()
