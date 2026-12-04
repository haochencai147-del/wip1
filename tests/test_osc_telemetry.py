import pathlib
import io
import socket
import struct
import sys
import tempfile
import unittest
from contextlib import redirect_stderr
from unittest.mock import patch

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from mechanical_control.config import load_system_config
from mechanical_control.sensors import SensorSample
from mechanical_control.telemetry import OscTelemetrySink, TelemetrySink
from screen_controller import build_parser, run


class RecordingLogger:
    def __init__(self):
        self.records = []

    def write(self, event, **fields):
        self.records.append((event, fields))


def decode_message(packet):
    def read_string(offset):
        end = packet.index(b"\0", offset)
        return packet[offset:end].decode("utf-8"), (end + 4) & ~3

    address, offset = read_string(0)
    tags, offset = read_string(offset)
    if tags == ",f":
        value = struct.unpack(">f", packet[offset:])[0]
    elif tags == ",i":
        value = struct.unpack(">i", packet[offset:])[0]
    else:
        raise AssertionError("Unexpected OSC type tags: " + tags)
    return address, value


class OscTelemetryTest(unittest.TestCase):
    def setUp(self):
        self.receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.receiver.bind(("127.0.0.1", 0))
        self.receiver.settimeout(0.1)
        self.addCleanup(self.receiver.close)
        self.logger = RecordingLogger()
        self.sink = OscTelemetrySink(
            "arduino-1", self.logger, port=self.receiver.getsockname()[1]
        )
        self.addCleanup(self.sink.close)

    def receive_pair(self):
        return dict(decode_message(self.receiver.recvfrom(1024)[0]) for _ in range(2))

    def test_real_udp_raw_values_and_timeout_are_preserved(self):
        self.sink.publish_sample("arduino-1", SensorSample(1, 1.0, 93.25, 518))
        self.assertEqual(self.receive_pair(), {
            "/esp/distance_raw": 93.25,
            "/esp/sound": 518,
        })
        self.sink.publish_sample("arduino-1", SensorSample(2, 1.1, 0.0, 0))
        self.assertEqual(self.receive_pair(), {
            "/esp/distance_raw": 0.0,
            "/esp/sound": 0,
        })

    def test_other_sources_and_unencodable_values_do_not_fake_data(self):
        self.sink.publish_sample("other", SensorSample(1, 1.0, 30.0, 500))
        self.sink.publish_sample("arduino-1", SensorSample(1, 1.0, 1e300, 500))
        with self.assertRaises(socket.timeout):
            self.receiver.recvfrom(1024)
        self.assertEqual(self.logger.records[0][0], "osc_error")

    def test_send_error_is_reported_without_propagating(self):
        self.sink.socket.close()
        stderr = io.StringIO()
        with redirect_stderr(stderr):
            self.sink.publish_sample("arduino-1", SensorSample(1, 1.0, 30.0, 500))
        self.assertIn("OSC output error", stderr.getvalue())
        self.assertEqual(self.logger.records[0][0], "osc_error")

    def test_no_io_sink_still_stores_snapshots(self):
        sink = TelemetrySink()
        sink.publish({"screen_id": "screen-1", "raw_distance_cm": None})
        self.assertIsNone(sink.latest["screen-1"]["raw_distance_cm"])

    def test_dry_run_routes_a_new_sample_without_esp_requests(self):
        class FakeSensor:
            error = None
            port = "fake-port"

            def __init__(self, config):
                self.config = config
                self.calls = 0

            def start(self):
                pass

            def wait_ready(self):
                pass

            def latest(self):
                self.calls += 1
                if self.calls == 1:
                    return None
                return SensorSample(1, 1.0, 93.25, 518)

            def close(self):
                pass

        with tempfile.TemporaryDirectory() as directory:
            args = build_parser().parse_args([
                "--dry-run", "--osc", "--duration-seconds", "0.06",
                "--log-file", str(pathlib.Path(directory) / "session.jsonl"),
            ])
            config = load_system_config(ROOT / "screen_config.json")
            with patch("screen_controller.ArduinoSensorInput", FakeSensor), \
                 patch("screen_controller.CommandReader.start"), \
                 patch("screen_controller.EspClient.status", side_effect=AssertionError("ESP read")), \
                 patch("screen_controller.EspClient.set_angle", side_effect=AssertionError("ESP write")), \
                 patch("screen_controller.OscTelemetrySink", return_value=self.sink):
                self.assertEqual(run(args, config), 0)
        self.assertEqual(self.receive_pair(), {
            "/esp/distance_raw": 93.25,
            "/esp/sound": 518,
        })
        with self.assertRaises(socket.timeout):
            self.receiver.recvfrom(1024)


if __name__ == "__main__":
    unittest.main()
