import json
import pathlib
import struct
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from controller import MotionLogic, load_config, osc_message, parse_sensor_line


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config(ROOT / "config.json")

    def test_parse_sensor_line(self):
        self.assertEqual(parse_sensor_line("27.50,612\n"), (27.5, 612))
        with self.assertRaises(ValueError):
            parse_sensor_line("bad line")

    def test_distance_hysteresis_and_safe_clamp(self):
        logic = MotionLogic(self.config)
        now = logic.started_at + 10
        for value in (40, 40, 25, 25, 25):
            logic.observe(value, 100, now, True)
            now += 1
        self.assertEqual(logic.distance_state, "near")
        self.assertEqual(logic.target["arm_big"], 87)
        logic.set_target("arm_big", 180)
        self.assertEqual(logic.target["arm_big"], 95)

    def test_invalid_distance_cannot_change_state_or_target(self):
        logic = MotionLogic(self.config)
        now = logic.started_at + 10
        for value in (25, 25, 25):
            logic.observe(value, 100, now, True)
            now += 1
        self.assertEqual(logic.distance_state, "near")
        self.assertEqual(logic.target["arm_big"], 87)

        # Move to a neutral target, then verify timeout/out-of-range readings
        # cannot reuse the previous near median and trigger another action.
        logic.set_target("arm_big", 90)
        self.assertIsNone(logic.observe(0.0, 100, now + 5, True))
        self.assertIsNone(logic.observe(999.0, 100, now + 6, True))
        self.assertEqual(logic.target["arm_big"], 90)

    def test_sound_can_be_disabled_without_affecting_raw_input(self):
        logic = MotionLogic(self.config)
        logic.observe(100, 1023, logic.started_at + 10, True)
        self.assertEqual(logic.sound_delta, 0.0)
        self.assertEqual(logic.target["arm_small"], 90)
        self.assertEqual(logic.target["gripper"], 90)

    def test_disabled_channels_never_generate_servo_writes(self):
        initial = {"arm_big": 90, "arm_small": 150, "gripper": 20}
        logic = MotionLogic(self.config, initial)
        logic.set_target("arm_big", 87)
        changed = logic.advance(1.0)
        self.assertEqual(set(changed), {"arm_big"})
        self.assertEqual(logic.current["arm_small"], 150)
        self.assertEqual(logic.current["gripper"], 20)

    def test_sound_calibration_blocks_actions(self):
        logic = MotionLogic(self.config)
        logic.observe(100, 100, logic.started_at + 1, True)
        logic.observe(100, 1000, logic.started_at + 2, True)
        self.assertEqual(logic.target["arm_small"], 90)
        self.assertEqual(logic.target["gripper"], 90)

    def test_osc_message_shape(self):
        packet = osc_message("/esp/sensors", 12.5, 123)
        self.assertTrue(packet.startswith(b"/esp/sensors\0"))
        self.assertIn(b",fi\0", packet)
        self.assertTrue(packet.endswith(struct.pack(">i", 123)))


if __name__ == "__main__":
    unittest.main()
