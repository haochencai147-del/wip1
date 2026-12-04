"""Sensor-to-motion mapping independent of serial, HTTP and audio I/O."""

import math
import statistics
from collections import deque
from .misreading import MisreadingEngine
from .motion_types import VoiceMeasurement


AXES = ("yaw", "depth", "tilt")


class ScreenMotion:
    """Owns targets and smoothing for one physical screen."""

    def __init__(
        self,
        screen_config,
        distance_config,
        voice_config,
        initial_angles,
        mode="normal",
        misreading_config=None,
        idle_config=None,
    ):
        self.screen_config = screen_config
        self.distance_config = distance_config
        self.voice_config = voice_config
        self.idle_config = idle_config or {"enabled": False}
        self.axes = screen_config["axes"]
        self.axis_automatic = {
            axis_name: bool(self.axes[axis_name].get("automatic_enabled", True))
            for axis_name in AXES
        }
        self.current = {}
        self.target = {}
        self.velocity = {}
        self.mapped_input = {axis_name: None for axis_name in AXES}
        self.compensated_input = {axis_name: None for axis_name in AXES}
        self.pre_compensation_target = {axis_name: None for axis_name in AXES}
        self.compensated_target = {axis_name: None for axis_name in AXES}
        for axis_name in AXES:
            axis = self.axes[axis_name]
            initial = float(initial_angles[axis["device"]])
            self.current[axis_name] = initial
            self.target[axis_name] = initial
            self.velocity[axis_name] = 0.0

        seed_offset = sum(ord(char) for char in screen_config["id"])
        self.misreading = MisreadingEngine(
            mode, misreading_config or {}, seed_offset=seed_offset
        )

        self.distance_window = deque(
            maxlen=max(1, int(distance_config["median_window"]))
        )
        self.depth_history = deque()
        self.filtered_distance = None
        self.distance_delta = 0.0
        self.interpreted_distance = None
        self.interpreted_distance_delta = 0.0
        self.yaw_state = "unknown"
        self.pending_yaw_state = None
        self.last_yaw_action = -float("inf")
        self.last_depth_action = -float("inf")
        self.last_tilt_action = -float("inf")
        self.last_voice = None
        self.last_interpreted_voice = None
        self.raw_sound_level = None
        self.sound_baseline = None
        self.sound_calibration_started = None
        self.sound_calibration_samples = 0
        self.sound_delta = 0.0
        self.sound_volume = 0.0
        self.sound_active = False
        self.sound_suppressed_until = -float("inf")
        self.presence_known = False
        self.person_present = False
        self.last_interaction_time = None
        self.idle_active = False

    def _clamp(self, axis_name, angle, automatic=False):
        axis = self.axes[axis_name]
        low_key = "auto_min_angle" if automatic else "min_angle"
        high_key = "auto_max_angle" if automatic else "max_angle"
        return max(float(axis[low_key]), min(float(axis[high_key]), float(angle)))

    def _apply_direction(self, axis_name, angle):
        axis = self.axes[axis_name]
        if float(axis.get("direction_sign", 1)) >= 0:
            return float(angle)
        center = float(axis["center_angle"])
        return center - (float(angle) - center)

    def _apply_input_mapping(self, axis_name, value, neutral):
        axis = self.axes[axis_name]
        mapped = float(neutral) + (float(value) - float(neutral)) * float(
            axis["input_gain"]
        )
        compensated = mapped
        compensation = axis["mechanical_compensation"]
        if compensation.get("enabled", False):
            compensated = float(neutral) + (mapped - float(neutral)) * float(
                compensation["input_gain"]
            )
        self.mapped_input[axis_name] = mapped
        self.compensated_input[axis_name] = compensated
        return compensated

    def _set_automatic_target(self, axis_name, angle):
        axis = self.axes[axis_name]
        center = float(axis["center_angle"])
        directed = self._apply_direction(axis_name, angle)
        mapped = center + (directed - center) * float(axis["angle_mapping_gain"])
        self.pre_compensation_target[axis_name] = mapped

        compensated = mapped
        compensation = axis["mechanical_compensation"]
        if compensation.get("enabled", False):
            offset = mapped - center
            if abs(offset) > 1e-9:
                magnitude = abs(offset) * float(compensation["angle_gain"])
                magnitude += float(compensation["deadband_degrees"])
                compensated = center + math.copysign(magnitude, offset)
        self.compensated_target[axis_name] = compensated
        self.set_axis_target(axis_name, compensated, automatic=True)

    def set_axis_target(self, axis_name, angle, automatic=False):
        if axis_name not in AXES:
            raise ValueError("unknown motion axis: " + axis_name)
        self.target[axis_name] = self._clamp(axis_name, angle, automatic=automatic)

    def hold(self):
        self.target = dict(self.current)
        self.velocity = {axis_name: 0.0 for axis_name in AXES}

    def set_axis_automatic(self, axis_name, enabled):
        if axis_name not in AXES:
            raise ValueError("unknown motion axis: " + axis_name)
        self.axis_automatic[axis_name] = bool(enabled)
        if not enabled:
            self.target[axis_name] = self.current[axis_name]
            self.velocity[axis_name] = 0.0

    def reset_targets(self):
        for axis_name in AXES:
            self.set_axis_target(axis_name, self.axes[axis_name]["center_angle"])

    def observe_distance(self, raw_distance, now, automatic):
        settings = self.distance_config
        if not settings["valid_min_cm"] <= raw_distance <= settings["valid_max_cm"]:
            return False

        self.distance_window.append(float(raw_distance))
        filtered = statistics.median(self.distance_window)
        self.filtered_distance = filtered
        self._update_presence(filtered, now)
        if self.idle_config.get("enabled", False) and not self.person_present:
            self.distance_delta = 0.0
            self.interpreted_distance = filtered
            self.interpreted_distance_delta = 0.0
            self.depth_history.clear()
            self.pending_yaw_state = None
            self.yaw_state = "unknown"
            return True
        delta = self._calculate_distance_delta(filtered, now)
        interpreted = self.misreading.process_distance(filtered, delta, now)
        if interpreted is None:
            return True
        self.interpreted_distance = interpreted.interpreted_cm
        self.interpreted_distance_delta = interpreted.interpreted_delta_cm
        self._update_yaw(interpreted.interpreted_cm, now, automatic)
        self._update_depth(interpreted.interpreted_delta_cm, now, automatic)
        return True

    def _update_presence(self, filtered, now):
        if not self.idle_config.get("enabled", False):
            return
        enter = float(self.idle_config["presence_enter_cm"])
        leave = float(self.idle_config["presence_exit_cm"])
        previous = self.person_present
        if not self.presence_known:
            self.person_present = float(filtered) <= enter
            self.presence_known = True
        elif float(filtered) <= enter:
            self.person_present = True
        elif float(filtered) >= leave:
            self.person_present = False
        if self.person_present:
            self.last_interaction_time = float(now)
            self.idle_active = False
        elif self.last_interaction_time is None or previous:
            self.last_interaction_time = float(now)

    def _update_yaw(self, filtered, now, automatic):
        settings = self.distance_config["yaw"]
        midpoint = (float(settings["near_cm"]) + float(settings["far_cm"])) / 2.0
        filtered = self._apply_input_mapping("yaw", filtered, midpoint)
        next_state = self.yaw_state
        if filtered <= settings["near_cm"]:
            next_state = "near"
        elif filtered >= settings["far_cm"]:
            next_state = "far"
        if next_state != self.yaw_state and next_state != "unknown":
            self.yaw_state = next_state
            self.pending_yaw_state = next_state

        cooled = now - self.last_yaw_action >= settings["cooldown_seconds"]
        if automatic and self.axis_automatic["yaw"] and cooled and self.pending_yaw_state:
            axis = self.axes["yaw"]
            angle = (
                axis["auto_min_angle"]
                if self.pending_yaw_state == "near"
                else axis["auto_max_angle"]
            )
            self._set_automatic_target("yaw", angle)
            self.pending_yaw_state = None
            self.last_yaw_action = now

    def _calculate_distance_delta(self, filtered, now):
        settings = self.distance_config["depth"]
        self.depth_history.append((now, filtered))
        cutoff = now - float(settings["window_seconds"])
        while len(self.depth_history) > 1 and self.depth_history[1][0] <= cutoff:
            self.depth_history.popleft()
        if len(self.depth_history) < 2:
            self.distance_delta = 0.0
            return 0.0

        previous = self.depth_history[0][1]
        delta = filtered - previous
        self.distance_delta = delta
        return delta

    def _update_depth(self, delta, now, automatic):
        settings = self.distance_config["depth"]
        delta = self._apply_input_mapping("depth", delta, 0.0)
        threshold = float(settings["change_threshold_cm"])
        cooled = now - self.last_depth_action >= settings["cooldown_seconds"]
        if (
            not automatic
            or not self.axis_automatic["depth"]
            or not cooled
            or abs(delta) < threshold
        ):
            return

        maximum = float(settings["max_change_cm"])
        sensitivity = max(0.0, float(settings["sensitivity"]))
        normalized = min(1.0, max(0.0, (abs(delta) - threshold) / (maximum - threshold)))
        normalized = min(1.0, normalized * sensitivity)
        minimum_offset = float(settings["min_offset_degrees"])
        maximum_offset = float(settings["max_offset_degrees"])
        offset = minimum_offset + normalized * (maximum_offset - minimum_offset)
        approach_sign = 1.0 if float(settings["approach_angle_sign"]) >= 0 else -1.0
        signed_offset = approach_sign * offset if delta < 0 else -approach_sign * offset
        center = float(self.axes["depth"]["center_angle"])
        self._set_automatic_target("depth", center + signed_offset)
        self.last_depth_action = now

    def observe_voice(self, measurement, now, automatic):
        self.last_voice = measurement
        interpreted = self.misreading.process_voice(measurement, now)
        if interpreted is None:
            return False
        self.last_interpreted_voice = interpreted
        if (
            not automatic
            or not self.axis_automatic["tilt"]
            or not self.voice_config.get("enabled", True)
        ):
            return False
        if interpreted.suppressed or not interpreted.speech_active:
            return False
        interval = float(self.voice_config["movement_update_seconds"])
        if now - self.last_tilt_action < interval:
            return False

        quiet = float(self.axes["tilt"]["auto_min_angle"])
        loud = float(self.axes["tilt"]["auto_max_angle"])
        volume = self._apply_input_mapping(
            "tilt", float(interpreted.volume_01), 0.5
        )
        volume = max(0.0, min(1.0, volume))
        angle = quiet + (loud - quiet) * volume
        self._set_automatic_target("tilt", angle)
        self.last_tilt_action = now
        return True

    def suppress_arduino_sound(self, now):
        holdoff = float(self.voice_config["servo_noise_holdoff_seconds"])
        self.sound_suppressed_until = max(
            self.sound_suppressed_until, float(now) + holdoff
        )

    def observe_arduino_sound(self, raw_level, now, automatic):
        """Map coarse Arduino A0 sound changes to tilt without computer audio."""
        if self.voice_config.get("source", "silero") != "arduino_a0":
            return False
        settings = self.voice_config["arduino_a0"]
        raw = float(raw_level)
        self.raw_sound_level = raw
        if self.sound_baseline is None:
            self.sound_baseline = raw
            self.sound_calibration_started = float(now)
            self.sound_calibration_samples = 1
            self.sound_active = False
            return False

        calibration_seconds = float(settings["calibration_seconds"])
        if float(now) - self.sound_calibration_started < calibration_seconds:
            if float(now) < self.sound_suppressed_until:
                self.sound_active = False
                self.sound_volume = 0.0
                return False
            self.sound_calibration_samples += 1
            self.sound_baseline += (
                raw - self.sound_baseline
            ) / self.sound_calibration_samples
            self.sound_delta = abs(raw - self.sound_baseline)
            self.sound_volume = 0.0
            self.sound_active = False
            return False

        delta = abs(raw - self.sound_baseline)
        self.sound_delta = delta
        threshold = float(settings["activity_threshold_adc"])
        if float(now) < self.sound_suppressed_until:
            self.sound_active = False
            self.sound_volume = 0.0
            return False
        alpha = float(settings["baseline_alpha"])
        maximum_step = float(settings["baseline_max_step_adc"])
        baseline_step = alpha * (raw - self.sound_baseline)
        baseline_step = max(-maximum_step, min(maximum_step, baseline_step))
        self.sound_baseline += baseline_step
        if delta < threshold:
            self.sound_active = False
            self.sound_volume = 0.0
            return False

        loud_delta = float(settings["loud_delta_adc"])
        volume = (delta - threshold) / (loud_delta - threshold)
        volume = max(0.0, min(1.0, volume))
        self.sound_active = True
        self.sound_volume = volume
        self.last_interaction_time = float(now)
        self.idle_active = False
        if (
            not automatic
            or not self.axis_automatic["tilt"]
            or not self.voice_config.get("enabled", True)
        ):
            return False
        interval = float(settings["movement_update_seconds"])
        if float(now) - self.last_tilt_action < interval:
            return False

        quiet = float(self.axes["tilt"]["auto_min_angle"])
        loud = float(self.axes["tilt"]["auto_max_angle"])
        mapped_volume = self._apply_input_mapping("tilt", volume, 0.5)
        mapped_volume = max(0.0, min(1.0, mapped_volume))
        self._set_automatic_target(
            "tilt", quiet + (loud - quiet) * mapped_volume
        )
        self.last_tilt_action = float(now)
        return True

    def update_idle(self, now, automatic):
        if (
            not self.idle_config.get("enabled", False)
            or not automatic
            or not self.presence_known
            or self.person_present
            or self.last_interaction_time is None
        ):
            return False
        delay = float(self.idle_config["return_after_seconds"])
        if float(now) - self.last_interaction_time < delay:
            return False
        changed = False
        for axis_name in AXES:
            center = float(self.axes[axis_name]["center_angle"])
            if abs(self.target[axis_name] - center) > 1e-6:
                self.set_axis_target(axis_name, center, automatic=True)
                changed = True
        self.idle_active = True
        return changed

    def advance(self, elapsed):
        changed = {}
        elapsed = max(0.0, min(0.5, float(elapsed)))
        for axis_name in AXES:
            before = self.current[axis_name]
            goal = self.target[axis_name]
            error = goal - before
            if abs(error) < 1e-6:
                after = goal
                self.velocity[axis_name] = 0.0
            else:
                axis = self.axes[axis_name]
                maximum_speed = float(axis["speed_dps"])
                acceleration = float(axis["acceleration_dps2"])
                stopping_speed = math.sqrt(max(0.0, 2.0 * acceleration * abs(error)))
                desired_velocity = math.copysign(
                    min(maximum_speed, stopping_speed), error
                )
                velocity = self.velocity[axis_name]
                velocity_step = acceleration * elapsed
                if abs(desired_velocity - velocity) <= velocity_step:
                    velocity = desired_velocity
                else:
                    velocity += math.copysign(
                        velocity_step, desired_velocity - velocity
                    )
                after = before + velocity * elapsed
                if (goal - before) * (goal - after) <= 0:
                    after = goal
                    velocity = 0.0
                self.velocity[axis_name] = velocity
            after = self._clamp(axis_name, after)
            self.current[axis_name] = after
            if int(round(before)) != int(round(after)):
                changed[self.axes[axis_name]["device"]] = int(round(after))
        return changed

    def snapshot(self):
        voice = self.last_voice
        interpreted_voice = self.last_interpreted_voice
        snapshot = {
            "screen_id": self.screen_config["id"],
            "raw_voice_rms": None if voice is None else voice.raw_rms,
            "voice_dbfs": None if voice is None else voice.dbfs,
            "vad_probability": None if voice is None else voice.probability,
            "speech_active": False if voice is None else voice.speech_active,
            "voice_suppressed": False if voice is None else voice.suppressed,
            "sound_source": self.voice_config.get("source", "silero"),
            "raw_sound_level": self.raw_sound_level,
            "sound_baseline": self.sound_baseline,
            "sound_delta": self.sound_delta,
            "sound_volume": self.sound_volume,
            "sound_active": self.sound_active,
            "presence_known": self.presence_known,
            "person_present": self.person_present,
            "idle_active": self.idle_active,
            "last_interaction_time": self.last_interaction_time,
            "filtered_distance": self.filtered_distance,
            "distance_delta": self.distance_delta,
            "interpreted_distance": self.interpreted_distance,
            "interpreted_distance_delta": self.interpreted_distance_delta,
            "interpreted_vad_probability": (
                None if interpreted_voice is None else interpreted_voice.probability
            ),
            "interpreted_voice_volume": (
                None if interpreted_voice is None else interpreted_voice.volume_01
            ),
            "yaw_state": self.yaw_state,
            "current": dict(self.current),
            "target": dict(self.target),
            "velocity": dict(self.velocity),
            "mapped_input": dict(self.mapped_input),
            "mechanically_compensated_input": dict(self.compensated_input),
            "pre_compensation_target": dict(self.pre_compensation_target),
            "mechanically_compensated_target": dict(self.compensated_target),
            "axis_automatic": dict(self.axis_automatic),
        }
        snapshot.update(self.misreading.snapshot())
        return snapshot
