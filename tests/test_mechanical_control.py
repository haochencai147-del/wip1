import copy
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from mechanical_control.config import SystemConfigError, load_system_config
from mechanical_control.motion import ScreenMotion, VoiceMeasurement
from mechanical_control.misreading import MisreadingEngine


class MechanicalControlTests(unittest.TestCase):
    def setUp(self):
        self.config = load_system_config(ROOT / "screen_config.json")
        self.screen = self.config["screens"][0]
        self.motion = ScreenMotion(
            self.screen,
            self.config["distance_control"],
            self.config["voice_control"],
            {"arm_big": 90, "arm_small": 90, "gripper": 90},
        )

    def test_yaw_hysteresis_and_invalid_reading(self):
        self.assertTrue(self.motion.observe_distance(25.0, 10.0, True))
        self.assertEqual(self.motion.target["yaw"], 78.0)
        self.assertEqual(self.motion.yaw_state, "near")

        self.motion.observe_distance(32.0, 14.0, True)
        self.assertEqual(self.motion.target["yaw"], 78.0)
        self.assertEqual(self.motion.yaw_state, "near")

        self.assertFalse(self.motion.observe_distance(0.0, 20.0, True))
        self.assertEqual(self.motion.target["yaw"], 78.0)

        for index in range(5):
            self.motion.observe_distance(40.0, 21.0 + index * 0.1, True)
        self.assertEqual(self.motion.yaw_state, "far")
        self.assertEqual(self.motion.target["yaw"], 102.0)

    def test_distance_change_controls_depth(self):
        self.motion.observe_distance(100.0, 10.0, True)
        self.motion.observe_distance(90.0, 10.2, True)
        self.assertGreater(self.motion.target["depth"], 90.0)
        first = self.motion.target["depth"]
        self.motion.observe_distance(89.5, 10.3, True)
        self.assertEqual(self.motion.target["depth"], first)

    def test_depth_mechanical_compensation_is_separate_and_safe(self):
        self.motion.observe_distance(100.0, 10.0, True)
        self.motion.observe_distance(90.0, 10.2, True)
        snapshot = self.motion.snapshot()
        self.assertNotEqual(
            snapshot["mapped_input"]["depth"],
            snapshot["mechanically_compensated_input"]["depth"],
        )
        self.assertNotEqual(
            snapshot["pre_compensation_target"]["depth"],
            snapshot["mechanically_compensated_target"]["depth"],
        )
        self.assertGreaterEqual(self.motion.target["depth"], 75.0)
        self.assertLessEqual(self.motion.target["depth"], 105.0)

    def test_increased_depth_and_tilt_response_remains_inside_limits(self):
        previous_screen = copy.deepcopy(self.screen)
        previous_screen["axes"]["depth"]["angle_mapping_gain"] = 1.4
        previous_screen["axes"]["tilt"]["angle_mapping_gain"] = 1.15
        voice = copy.deepcopy(self.config["voice_control"])
        voice["arduino_a0"]["calibration_seconds"] = 0.2
        previous = ScreenMotion(
            previous_screen, self.config["distance_control"], voice,
            {"arm_big": 90, "arm_small": 90, "gripper": 90},
        )
        current = ScreenMotion(
            self.screen, self.config["distance_control"], voice,
            {"arm_big": 90, "arm_small": 90, "gripper": 90},
        )
        for motion in (previous, current):
            motion.observe_distance(40.0, 1.0, True)
            motion.observe_distance(38.0, 1.1, True)
            motion.observe_arduino_sound(100, 1.0, True)
            motion.observe_arduino_sound(113, 1.3, True)

        self.assertGreater(current.target["depth"], previous.target["depth"])
        self.assertGreater(current.target["tilt"], previous.target["tilt"])
        self.assertEqual(current.target["yaw"], previous.target["yaw"])
        for axis in ("depth", "tilt"):
            self.assertGreaterEqual(
                current.target[axis], self.screen["axes"][axis]["auto_min_angle"]
            )
            self.assertLessEqual(
                current.target[axis], self.screen["axes"][axis]["auto_max_angle"]
            )

        current.observe_distance(100.0, 2.0, True)
        current.observe_arduino_sound(1023, 2.0, True)
        for axis in ("depth", "tilt"):
            self.assertGreaterEqual(
                current.target[axis], self.screen["axes"][axis]["auto_min_angle"]
            )
            self.assertLessEqual(
                current.target[axis], self.screen["axes"][axis]["auto_max_angle"]
            )

    def test_only_detected_voice_changes_tilt(self):
        silence = VoiceMeasurement(1, 0.001, -60, 0.05, False, 0.0)
        self.assertFalse(self.motion.observe_voice(silence, 1.0, True))
        self.assertEqual(self.motion.target["tilt"], 90.0)

        voice = VoiceMeasurement(2, 0.1, -20, 0.95, True, 1.0)
        self.assertTrue(self.motion.observe_voice(voice, 2.0, True))
        self.assertEqual(self.motion.target["tilt"], 98.0)

        suppressed = VoiceMeasurement(3, 0.1, -20, 0.95, True, 0.0, True)
        self.assertFalse(self.motion.observe_voice(suppressed, 3.0, True))
        self.assertEqual(self.motion.target["tilt"], 98.0)

    def test_arduino_a0_sound_controls_tilt_after_calibration(self):
        voice_config = copy.deepcopy(self.config["voice_control"])
        voice_config["source"] = "arduino_a0"
        voice_config["arduino_a0"]["calibration_seconds"] = 0.2
        motion = ScreenMotion(
            self.screen,
            self.config["distance_control"],
            voice_config,
            {"arm_big": 90, "arm_small": 90, "gripper": 90},
        )
        self.assertFalse(motion.observe_arduino_sound(100, 1.0, True))
        self.assertFalse(motion.observe_arduino_sound(101, 1.1, True))
        self.assertFalse(motion.observe_arduino_sound(100, 1.3, True))
        self.assertTrue(motion.observe_arduino_sound(130, 1.6, True))
        self.assertTrue(motion.sound_active)
        self.assertGreater(motion.target["tilt"], 90.0)

        previous_target = motion.target["tilt"]
        motion.suppress_arduino_sound(2.0)
        self.assertFalse(motion.observe_arduino_sound(150, 2.1, True))
        self.assertEqual(motion.target["tilt"], previous_target)

    def test_idle_returns_all_axes_to_center_and_presence_wakes(self):
        motion = ScreenMotion(
            self.screen,
            self.config["distance_control"],
            self.config["voice_control"],
            {"arm_big": 90, "arm_small": 90, "gripper": 90},
            idle_config=self.config["idle_control"],
        )
        motion.set_axis_target("yaw", 102)
        motion.set_axis_target("depth", 75)
        motion.set_axis_target("tilt", 98)

        motion.observe_distance(80.0, 1.0, True)
        self.assertFalse(motion.person_present)
        self.assertEqual(motion.target["yaw"], 102.0)
        self.assertFalse(motion.update_idle(4.9, True))
        self.assertTrue(motion.update_idle(5.1, True))
        self.assertTrue(motion.idle_active)
        self.assertEqual(
            motion.target,
            {"yaw": 90.0, "depth": 90.0, "tilt": 90.0},
        )

        for index in range(5):
            motion.observe_distance(50.0, 6.0 + index * 0.1, True)
        self.assertTrue(motion.person_present)
        self.assertFalse(motion.idle_active)
        self.assertEqual(motion.target["yaw"], 102.0)

    def test_independent_limits_and_smoothing(self):
        self.motion.set_axis_target("yaw", 180)
        self.motion.set_axis_target("depth", 0)
        self.assertEqual(self.motion.target["yaw"], 102.0)
        self.assertEqual(self.motion.target["depth"], 75.0)
        changed = self.motion.advance(0.25)
        self.assertEqual(changed["arm_big"], 91)
        self.assertEqual(changed["arm_small"], 89)

    def test_automatic_off_holds_sensor_targets(self):
        self.motion.observe_distance(25.0, 10.0, False)
        self.assertEqual(self.motion.target["yaw"], 90.0)
        voice = VoiceMeasurement(2, 0.1, -20, 0.95, True, 1.0)
        self.motion.observe_voice(voice, 10.0, False)
        self.assertEqual(self.motion.target["tilt"], 90.0)

    def test_individual_axis_automatic_switch(self):
        self.motion.set_axis_automatic("yaw", False)
        self.motion.observe_distance(25.0, 10.0, True)
        self.assertEqual(self.motion.target["yaw"], 90.0)
        self.motion.set_axis_automatic("yaw", True)
        self.motion.observe_distance(25.0, 14.0, True)
        self.assertEqual(self.motion.target["yaw"], 78.0)

    def test_direction_can_be_reversed_per_axis(self):
        screen = copy.deepcopy(self.screen)
        screen["axes"]["yaw"]["direction_sign"] = -1
        motion = ScreenMotion(
            screen,
            self.config["distance_control"],
            self.config["voice_control"],
            {"arm_big": 90, "arm_small": 90, "gripper": 90},
        )
        motion.observe_distance(25.0, 10.0, True)
        self.assertEqual(motion.target["yaw"], 102.0)

    def test_normal_mode_is_true_misreading_bypass(self):
        engine = MisreadingEngine("normal", self.config["misreading"])
        result = engine.process_distance(42.0, -3.0, 1.0)
        self.assertEqual(result.interpreted_cm, 42.0)
        self.assertEqual(result.interpreted_delta_cm, -3.0)
        self.assertEqual(engine.distance_accumulated_error, 0.0)

    def test_misreading_delay_and_accumulation(self):
        config = copy.deepcopy(self.config["misreading"])
        config["delayed_response"]["distance_seconds"] = 0.5
        engine = MisreadingEngine("misreading", config)
        self.assertIsNone(engine.process_distance(40.0, -2.0, 1.0))
        result = engine.process_distance(41.0, -1.0, 1.6)
        self.assertIsNotNone(result)
        self.assertNotEqual(result.interpreted_cm, result.filtered_cm)
        self.assertNotEqual(engine.distance_accumulated_error, 0.0)

    def test_extreme_misreading_still_uses_automatic_safety_range(self):
        config = copy.deepcopy(self.config["misreading"])
        config["delayed_response"]["enabled"] = False
        config["data_misreading"]["distance_bias_cm"] = 1000.0
        config["error_amplification"]["distance_deviation_gain"] = 100.0
        motion = ScreenMotion(
            self.screen,
            self.config["distance_control"],
            self.config["voice_control"],
            {"arm_big": 90, "arm_small": 90, "gripper": 90},
            mode="misreading",
            misreading_config=config,
        )
        motion.observe_distance(25.0, 10.0, True)
        self.assertGreaterEqual(
            motion.target["yaw"], self.screen["axes"]["yaw"]["auto_min_angle"]
        )
        self.assertLessEqual(
            motion.target["yaw"], self.screen["axes"]["yaw"]["auto_max_angle"]
        )

    def test_acceleration_is_limited(self):
        self.motion.set_axis_target("yaw", 94.0, automatic=True)
        self.motion.advance(0.05)
        self.assertLessEqual(abs(self.motion.velocity["yaw"]), 0.81)
        self.assertLess(self.motion.current["yaw"], 90.1)

    def test_misreading_mechanisms_can_all_be_disabled(self):
        config = copy.deepcopy(self.config["misreading"])
        config["data_misreading"]["enabled"] = False
        config["error_amplification"]["enabled"] = False
        config["error_accumulation"]["enabled"] = False
        config["delayed_response"]["enabled"] = False
        engine = MisreadingEngine("misreading", config)
        result = engine.process_distance(42.0, -3.0, 1.0)
        self.assertEqual(result.interpreted_cm, 42.0)
        self.assertEqual(result.interpreted_delta_cm, -3.0)

    def test_voice_misreading_changes_volume_but_not_noise_into_voice(self):
        config = copy.deepcopy(self.config["misreading"])
        config["delayed_response"]["enabled"] = False
        engine = MisreadingEngine("misreading", config)
        noise = VoiceMeasurement(1.0, 0.02, -34.0, 0.2, False, 0.4)
        interpreted = engine.process_voice(noise, 1.0)
        self.assertFalse(interpreted.speech_active)
        self.assertNotEqual(interpreted.volume_01, noise.volume_01)

    def test_config_supports_more_screen_entries(self):
        config = copy.deepcopy(self.config)
        second = copy.deepcopy(config["screens"][0])
        second["id"] = "screen-2"
        second["esp_base_url"] = "http://192.168.5.1"
        config["screens"].append(second)
        self.assertEqual(len(config["screens"]), 2)


if __name__ == "__main__":
    unittest.main()
