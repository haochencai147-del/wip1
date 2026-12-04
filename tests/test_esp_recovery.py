import copy
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from controller import EspError
from mechanical_control.config import load_system_config
from mechanical_control.motion import ScreenMotion
from screen_controller import ScreenUnit


class RecordingLogger:
    def __init__(self):
        self.records = []

    def write(self, event, **fields):
        self.records.append((event, fields))


class FlakyEspClient:
    def __init__(self, failures):
        self.failures = failures
        self.set_calls = 0
        self.status_calls = 0
        self.angles = [90, 88, 90]

    def set_angle(self, device, angle):
        del device, angle
        self.set_calls += 1
        if self.failures > 0:
            self.failures -= 1
            raise EspError("simulated timeout")

    def status(self):
        self.status_calls += 1
        if self.failures > 0:
            self.failures -= 1
            raise EspError("simulated status timeout")
        return {"a": list(self.angles)}


class EspRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.system = load_system_config(ROOT / "screen_config.json")
        self.screen = self.system["screens"][0]

    def make_unit(self, client):
        unit = ScreenUnit.__new__(ScreenUnit)
        unit.config = self.screen
        unit.id = self.screen["id"]
        unit.recovery_config = copy.deepcopy(self.system["esp_recovery"])
        unit.recovery_config["retry_delay_seconds"] = 0.0
        unit.client = client
        unit.dry_run = False
        unit.automatic = True
        unit.last_http = {
            axis["device"]: -float("inf")
            for axis in self.screen["axes"].values()
        }
        unit.error = None
        unit.esp_status = None
        unit.recovering = False
        unit.resume_automatic = False
        unit.next_recovery_probe = 0.0
        unit.successful_recovery_probes = 0
        unit.motion = ScreenMotion(
            self.screen,
            self.system["distance_control"],
            self.system["voice_control"],
            {"arm_big": 90, "arm_small": 90, "gripper": 90},
        )
        return unit

    def test_transient_timeout_succeeds_on_third_attempt(self):
        client = FlakyEspClient(failures=2)
        unit = self.make_unit(client)
        logger = RecordingLogger()

        unit.send_changes(
            {"arm_small": 91}, 10.0, 0.0, None, logger
        )

        self.assertEqual(client.set_calls, 3)
        self.assertTrue(unit.automatic)
        self.assertFalse(unit.recovering)
        commands = [fields for event, fields in logger.records if event == "servo_command"]
        self.assertEqual(commands[-1]["result"], "ok")
        self.assertEqual(commands[-1]["attempts"], 3)

    def test_recovery_resyncs_angles_and_resumes_automatic(self):
        client = FlakyEspClient(failures=3)
        unit = self.make_unit(client)
        logger = RecordingLogger()

        unit.send_changes(
            {"arm_small": 91}, 10.0, 0.0, None, logger
        )
        self.assertFalse(unit.automatic)
        self.assertTrue(unit.recovering)
        self.assertTrue(unit.resume_automatic)

        self.assertFalse(unit.attempt_recovery(12.0, logger))
        self.assertTrue(unit.recovering)
        self.assertTrue(unit.attempt_recovery(14.0, logger))

        self.assertFalse(unit.recovering)
        self.assertTrue(unit.automatic)
        self.assertEqual(unit.motion.current["depth"], 88.0)
        self.assertEqual(unit.motion.target["depth"], 88.0)
        self.assertTrue(any(event == "esp_recovered" for event, _ in logger.records))


if __name__ == "__main__":
    unittest.main()
