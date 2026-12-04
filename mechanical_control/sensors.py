"""Threaded Arduino sensor inputs that preserve every raw sample."""

import threading
import time
from dataclasses import dataclass

import serial

from controller import choose_serial_port, parse_sensor_line


@dataclass(frozen=True)
class SensorSample:
    sequence: int
    timestamp: float
    raw_distance_cm: float
    raw_sound_level: int


class ArduinoSensorInput:
    def __init__(self, source_config):
        self.config = source_config
        self.port = choose_serial_port(source_config.get("port", "auto"))
        self._latest = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._thread = None
        self.error = None
        self.bad_lines = 0

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        sequence = 0
        try:
            with serial.Serial(
                self.port,
                int(self.config.get("baud", 115200)),
                timeout=float(self.config.get("timeout_seconds", 0.25)),
            ) as connection:
                time.sleep(1.5)
                connection.reset_input_buffer()
                self._ready.set()
                while not self._stop.is_set():
                    raw = connection.readline()
                    if not raw:
                        continue
                    try:
                        distance, sound = parse_sensor_line(raw.decode("utf-8"))
                    except (UnicodeDecodeError, ValueError):
                        self.bad_lines += 1
                        continue
                    sequence += 1
                    sample = SensorSample(
                        sequence=sequence,
                        timestamp=time.monotonic(),
                        raw_distance_cm=distance,
                        raw_sound_level=sound,
                    )
                    with self._lock:
                        self._latest = sample
        except Exception as exc:  # surfaced to the main thread
            self.error = exc
            self._ready.set()

    def wait_ready(self, timeout=5.0):
        if not self._ready.wait(timeout):
            raise RuntimeError("sensor {} did not open in time".format(self.config["id"]))
        if self.error:
            raise RuntimeError(
                "sensor {} failed: {}".format(self.config["id"], self.error)
            )

    def latest(self):
        with self._lock:
            return self._latest

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
