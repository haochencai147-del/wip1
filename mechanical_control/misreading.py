"""Configurable, deterministic sensor misinterpretation pipeline."""

import math
import random
from collections import deque
from dataclasses import dataclass

from .motion_types import VoiceMeasurement


@dataclass(frozen=True)
class InterpretedDistance:
    filtered_cm: float
    interpreted_cm: float
    filtered_delta_cm: float
    interpreted_delta_cm: float


class MisreadingEngine:
    """Transforms data only in misreading mode; normal mode is a true bypass."""

    def __init__(self, mode, config, seed_offset=0):
        if mode not in ("normal", "misreading"):
            raise ValueError("mode must be normal or misreading")
        self.mode = mode
        self.config = config
        self.random = random.Random(int(config.get("seed", 0)) + int(seed_offset))
        self.distance_accumulated_error = 0.0
        self.voice_accumulated_error = 0.0
        self._last_distance_time = None
        self._last_voice_time = None
        self._distance_queue = deque()
        self._voice_queue = deque()
        self.latest_distance = None
        self.latest_voice = None

    @staticmethod
    def _decay(value, rate, elapsed):
        return value * math.exp(-max(0.0, rate) * max(0.0, elapsed))

    def process_distance(self, filtered, delta, now):
        if self.mode == "normal":
            result = InterpretedDistance(filtered, filtered, delta, delta)
            self.latest_distance = result
            return result

        data = self.config["data_misreading"]
        amplification = self.config["error_amplification"]
        accumulation = self.config["error_accumulation"]
        delay = self.config["delayed_response"]

        interpreted = float(filtered)
        interpreted_delta = float(delta)
        if data.get("enabled", True):
            reference = float(data["distance_reference_cm"])
            interpreted = reference + (interpreted - reference) * float(data["distance_scale"])
            interpreted += float(data["distance_bias_cm"])
            interpreted_delta *= float(data["distance_direction_sign"])
            if self.random.random() < float(data["distance_flip_probability"]):
                interpreted = reference - (interpreted - reference)
                interpreted_delta *= -1.0

        if amplification.get("enabled", True):
            reference = float(data["distance_reference_cm"])
            interpreted = reference + (interpreted - reference) * float(
                amplification["distance_deviation_gain"]
            )
            interpreted_delta *= float(amplification["distance_delta_gain"])

        error = interpreted - float(filtered)
        elapsed = 0.0 if self._last_distance_time is None else now - self._last_distance_time
        self._last_distance_time = now
        if accumulation.get("enabled", True):
            self.distance_accumulated_error = self._decay(
                self.distance_accumulated_error,
                float(accumulation["distance_decay_per_second"]),
                elapsed,
            )
            self.distance_accumulated_error += (
                error * float(accumulation["distance_gain_per_second"]) * elapsed
            )
            maximum = abs(float(accumulation["distance_max_cm"]))
            self.distance_accumulated_error = max(
                -maximum, min(maximum, self.distance_accumulated_error)
            )
            interpreted += self.distance_accumulated_error
            interpreted_delta += self.distance_accumulated_error * float(
                accumulation["distance_delta_coupling"]
            )

        result = InterpretedDistance(
            filtered_cm=float(filtered),
            interpreted_cm=interpreted,
            filtered_delta_cm=float(delta),
            interpreted_delta_cm=interpreted_delta,
        )
        delay_seconds = (
            float(delay["distance_seconds"]) if delay.get("enabled", True) else 0.0
        )
        self._distance_queue.append((now + delay_seconds, result))
        due = None
        while self._distance_queue and self._distance_queue[0][0] <= now:
            due = self._distance_queue.popleft()[1]
        if due is not None:
            self.latest_distance = due
        return due

    def process_voice(self, measurement, now):
        if self.mode == "normal":
            self.latest_voice = measurement
            return measurement

        data = self.config["data_misreading"]
        amplification = self.config["error_amplification"]
        accumulation = self.config["error_accumulation"]
        delay = self.config["delayed_response"]

        probability = float(measurement.probability)
        volume = float(measurement.volume_01)
        active = bool(measurement.speech_active)
        if data.get("enabled", True):
            probability += float(data["voice_probability_bias"])
            volume += float(data["voice_volume_bias"])
            if self.random.random() < float(data["voice_invert_probability"]):
                volume = 1.0 - volume

        if amplification.get("enabled", True):
            volume = 0.5 + (volume - 0.5) * float(
                amplification["voice_volume_gain"]
            )

        unclamped_volume = volume
        elapsed = 0.0 if self._last_voice_time is None else now - self._last_voice_time
        self._last_voice_time = now
        if accumulation.get("enabled", True):
            self.voice_accumulated_error = self._decay(
                self.voice_accumulated_error,
                float(accumulation["voice_decay_per_second"]),
                elapsed,
            )
            self.voice_accumulated_error += (
                (unclamped_volume - float(measurement.volume_01))
                * float(accumulation["voice_gain_per_second"])
                * elapsed
            )
            maximum = abs(float(accumulation["voice_max"]))
            self.voice_accumulated_error = max(
                -maximum, min(maximum, self.voice_accumulated_error)
            )
            volume += self.voice_accumulated_error

        probability = max(0.0, min(1.0, probability))
        volume = max(0.0, min(1.0, volume))
        if data.get("allow_false_voice", False):
            active = active or probability >= float(data["false_voice_threshold"])
        interpreted = VoiceMeasurement(
            timestamp=measurement.timestamp,
            raw_rms=measurement.raw_rms,
            dbfs=measurement.dbfs,
            probability=probability,
            speech_active=active,
            volume_01=volume,
            suppressed=measurement.suppressed,
        )
        delay_seconds = (
            float(delay["voice_seconds"]) if delay.get("enabled", True) else 0.0
        )
        self._voice_queue.append((now + delay_seconds, interpreted))
        due = None
        while self._voice_queue and self._voice_queue[0][0] <= now:
            due = self._voice_queue.popleft()[1]
        if due is not None:
            self.latest_voice = due
        return due

    def snapshot(self):
        distance = self.latest_distance
        voice = self.latest_voice
        return {
            "mode": self.mode,
            "misread_distance_cm": None if distance is None else distance.interpreted_cm,
            "misread_distance_delta_cm": None if distance is None else distance.interpreted_delta_cm,
            "distance_accumulated_error": self.distance_accumulated_error,
            "misread_voice_probability": None if voice is None else voice.probability,
            "misread_voice_volume": None if voice is None else voice.volume_01,
            "voice_accumulated_error": self.voice_accumulated_error,
        }
