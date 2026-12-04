import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from axis_calibration import validate_axis


class AxisCalibrationTests(unittest.TestCase):
    def test_stage3_range_is_valid(self):
        validate_axis({
            "min_angle": 85,
            "auto_min_angle": 86,
            "center_angle": 90,
            "auto_max_angle": 94,
            "max_angle": 95,
            "speed_dps": 5,
            "acceleration_dps2": 12,
            "direction_sign": 1,
            "input_gain": 1.0,
            "angle_mapping_gain": 1.0,
            "mechanical_compensation": {
                "enabled": False,
                "input_gain": 1.0,
                "angle_gain": 1.0,
                "deadband_degrees": 0.0,
            },
        })

    def test_hard_limit_cannot_expand_beyond_stage3_envelope(self):
        with self.assertRaises(ValueError):
            validate_axis({
                "min_angle": 84,
                "auto_min_angle": 86,
                "center_angle": 90,
                "auto_max_angle": 94,
                "max_angle": 96,
                "speed_dps": 5,
                "acceleration_dps2": 12,
                "direction_sign": 1,
                "input_gain": 1.0,
                "angle_mapping_gain": 1.0,
                "mechanical_compensation": {
                    "enabled": False,
                    "input_gain": 1.0,
                    "angle_gain": 1.0,
                    "deadband_degrees": 0.0,
                },
            })

    def test_yaw_expanded_range_is_valid(self):
        validate_axis({
            "min_angle": 78,
            "auto_min_angle": 78,
            "center_angle": 90,
            "auto_max_angle": 102,
            "max_angle": 102,
            "speed_dps": 6,
            "acceleration_dps2": 16,
            "direction_sign": 1,
            "input_gain": 1.15,
            "angle_mapping_gain": 1.1,
            "mechanical_compensation": {
                "enabled": False,
                "input_gain": 1.0,
                "angle_gain": 1.0,
                "deadband_degrees": 0.0,
            },
        }, "yaw")

    def test_yaw_cannot_expand_beyond_current_envelope(self):
        with self.assertRaises(ValueError):
            validate_axis({
                "min_angle": 77,
                "auto_min_angle": 78,
                "center_angle": 90,
                "auto_max_angle": 102,
                "max_angle": 103,
                "speed_dps": 6,
                "acceleration_dps2": 16,
                "direction_sign": 1,
                "input_gain": 1.15,
                "angle_mapping_gain": 1.1,
                "mechanical_compensation": {
                    "enabled": False,
                    "input_gain": 1.0,
                    "angle_gain": 1.0,
                    "deadband_degrees": 0.0,
                },
            }, "yaw")

    def test_tilt_expanded_range_is_valid(self):
        validate_axis({
            "min_angle": 82,
            "auto_min_angle": 82,
            "center_angle": 90,
            "auto_max_angle": 98,
            "max_angle": 98,
            "speed_dps": 5,
            "acceleration_dps2": 12,
            "direction_sign": 1,
            "input_gain": 1.2,
            "angle_mapping_gain": 1.15,
            "mechanical_compensation": {
                "enabled": False,
                "input_gain": 1.0,
                "angle_gain": 1.0,
                "deadband_degrees": 0.0,
            },
        }, "tilt")

    def test_tilt_cannot_expand_beyond_current_envelope(self):
        with self.assertRaises(ValueError):
            validate_axis({
                "min_angle": 81,
                "auto_min_angle": 82,
                "center_angle": 90,
                "auto_max_angle": 98,
                "max_angle": 99,
                "speed_dps": 5,
                "acceleration_dps2": 12,
                "direction_sign": 1,
                "input_gain": 1.2,
                "angle_mapping_gain": 1.15,
                "mechanical_compensation": {
                    "enabled": False,
                    "input_gain": 1.0,
                    "angle_gain": 1.0,
                    "deadband_degrees": 0.0,
                },
            }, "tilt")

    def test_depth_stage3_expanded_range_is_valid(self):
        validate_axis({
            "min_angle": 75,
            "auto_min_angle": 75,
            "center_angle": 90,
            "auto_max_angle": 105,
            "max_angle": 105,
            "speed_dps": 5,
            "acceleration_dps2": 12,
            "direction_sign": 1,
            "input_gain": 1.5,
            "angle_mapping_gain": 1.4,
            "mechanical_compensation": {
                "enabled": True,
                "input_gain": 1.6,
                "angle_gain": 1.5,
                "deadband_degrees": 0.6,
            },
        }, "depth")

    def test_depth_cannot_expand_beyond_stage3_envelope(self):
        with self.assertRaises(ValueError):
            validate_axis({
                "min_angle": 74,
                "auto_min_angle": 75,
                "center_angle": 90,
                "auto_max_angle": 105,
                "max_angle": 106,
                "speed_dps": 5,
                "acceleration_dps2": 12,
                "direction_sign": 1,
                "input_gain": 1.5,
                "angle_mapping_gain": 1.4,
                "mechanical_compensation": {
                    "enabled": True,
                    "input_gain": 1.6,
                    "angle_gain": 1.5,
                    "deadband_degrees": 0.6,
                },
            }, "depth")


if __name__ == "__main__":
    unittest.main()
