"""Configuration loading and safety validation."""

import json
from pathlib import Path

from controller import DEVICES


AXES = ("yaw", "depth", "tilt")


class SystemConfigError(ValueError):
    pass


def _require(condition, message):
    if not condition:
        raise SystemConfigError(message)


def load_system_config(path):
    with Path(path).open("r", encoding="utf-8") as handle:
        config = json.load(handle)

    sources = config.get("sensor_sources", [])
    source_ids = [item.get("id") for item in sources]
    _require(source_ids and None not in source_ids, "sensor_sources need IDs")
    _require(len(source_ids) == len(set(source_ids)), "duplicate sensor source ID")

    screens = config.get("screens", [])
    screen_ids = [item.get("id") for item in screens]
    _require(screen_ids and None not in screen_ids, "screens need IDs")
    _require(len(screen_ids) == len(set(screen_ids)), "duplicate screen ID")

    recovery = config["esp_recovery"]
    _require(float(recovery["request_timeout_seconds"]) > 0,
             "ESP request timeout must be positive")
    _require(int(recovery["command_attempts"]) >= 1,
             "ESP command attempts must be at least 1")
    _require(float(recovery["retry_delay_seconds"]) >= 0,
             "ESP retry delay must not be negative")
    _require(float(recovery["probe_interval_seconds"]) > 0,
             "ESP recovery probe interval must be positive")
    _require(int(recovery["successful_probes_to_resume"]) >= 1,
             "ESP recovery needs at least one successful probe")

    idle = config["idle_control"]
    _require(
        float(idle["presence_enter_cm"]) < float(idle["presence_exit_cm"]),
        "idle presence enter distance must be below exit distance",
    )
    _require(float(idle["return_after_seconds"]) >= 0,
             "idle return delay must not be negative")

    for screen in screens:
        screen_id = screen["id"]
        _require(screen.get("sensor_source") in source_ids,
                 "{} has unknown sensor_source".format(screen_id))
        _require(str(screen.get("esp_base_url", "")).startswith("http://"),
                 "{} needs an http:// ESP URL".format(screen_id))
        axes = screen.get("axes", {})
        _require(set(axes) == set(AXES),
                 "{} must configure yaw, depth and tilt".format(screen_id))
        devices = []
        for axis_name in AXES:
            axis = axes[axis_name]
            device = axis.get("device")
            devices.append(device)
            _require(device in DEVICES,
                     "{} {} has unknown device".format(screen_id, axis_name))
            low = float(axis["min_angle"])
            center = float(axis["center_angle"])
            high = float(axis["max_angle"])
            auto_low = float(axis["auto_min_angle"])
            auto_high = float(axis["auto_max_angle"])
            _require(0 <= low <= center <= high <= 180,
                     "{} {} has unsafe center/limits".format(screen_id, axis_name))
            _require(low <= auto_low <= center <= auto_high <= high,
                     "{} {} automatic range must stay inside hard limits".format(
                         screen_id, axis_name
                     ))
            _require(float(axis["speed_dps"]) > 0,
                     "{} {} speed must be positive".format(screen_id, axis_name))
            _require(float(axis["acceleration_dps2"]) > 0,
                     "{} {} acceleration must be positive".format(screen_id, axis_name))
            _require(float(axis["direction_sign"]) in (-1.0, 1.0),
                     "{} {} direction_sign must be -1 or 1".format(
                         screen_id, axis_name
                     ))
            _require(float(axis["input_gain"]) >= 0,
                     "{} {} input_gain must not be negative".format(
                         screen_id, axis_name
                     ))
            _require(float(axis["angle_mapping_gain"]) >= 0,
                     "{} {} angle_mapping_gain must not be negative".format(
                         screen_id, axis_name
                     ))
            compensation = axis["mechanical_compensation"]
            _require(float(compensation["input_gain"]) >= 0,
                     "{} {} compensation input_gain must not be negative".format(
                         screen_id, axis_name
                     ))
            _require(float(compensation["angle_gain"]) >= 0,
                     "{} {} compensation angle_gain must not be negative".format(
                         screen_id, axis_name
                     ))
            _require(float(compensation["deadband_degrees"]) >= 0,
                     "{} {} deadband compensation must not be negative".format(
                         screen_id, axis_name
                     ))
        _require(len(set(devices)) == 3,
                 "{} axes must use three different ESP channels".format(screen_id))

    distance = config["distance_control"]
    _require(distance["valid_min_cm"] < distance["valid_max_cm"],
             "invalid distance range")
    yaw = distance["yaw"]
    _require(yaw["near_cm"] < yaw["far_cm"],
             "yaw near_cm must be below far_cm")
    depth = distance["depth"]
    _require(0 < depth["change_threshold_cm"] < depth["max_change_cm"],
             "invalid depth change thresholds")

    voice = config["voice_control"]
    _require(voice.get("source", "silero") in ("silero", "arduino_a0"),
             "voice source must be silero or arduino_a0")
    _require(int(voice["sample_rate"]) == 16000,
             "Silero streaming configuration must use 16000 Hz")
    _require(int(voice["frame_samples"]) == 512,
             "Silero 16 kHz streaming frames must contain 512 samples")
    _require(0 <= float(voice["vad_threshold"]) <= 1,
             "vad_threshold must be 0..1")
    _require(float(voice["volume_floor_dbfs"]) < float(voice["volume_ceiling_dbfs"]),
             "voice volume floor must be below ceiling")
    arduino_sound = voice["arduino_a0"]
    _require(float(arduino_sound["calibration_seconds"]) >= 0,
             "Arduino sound calibration time must not be negative")
    _require(float(arduino_sound["activity_threshold_adc"]) > 0,
             "Arduino sound threshold must be positive")
    _require(
        float(arduino_sound["loud_delta_adc"])
        > float(arduino_sound["activity_threshold_adc"]),
        "Arduino loud sound delta must exceed its activity threshold",
    )
    _require(0 <= float(arduino_sound["baseline_alpha"]) <= 1,
             "Arduino sound baseline alpha must be 0..1")
    _require(float(arduino_sound["baseline_max_step_adc"]) > 0,
             "Arduino sound baseline step must be positive")
    _require(float(arduino_sound["movement_update_seconds"]) > 0,
             "Arduino sound movement interval must be positive")

    misreading = config["misreading"]
    data = misreading["data_misreading"]
    amplification = misreading["error_amplification"]
    accumulation = misreading["error_accumulation"]
    delay = misreading["delayed_response"]
    _require(0 <= float(data["distance_flip_probability"]) <= 1,
             "distance_flip_probability must be 0..1")
    _require(0 <= float(data["voice_invert_probability"]) <= 1,
             "voice_invert_probability must be 0..1")
    _require(float(amplification["distance_deviation_gain"]) >= 0,
             "distance_deviation_gain must not be negative")
    _require(float(amplification["distance_delta_gain"]) >= 0,
             "distance_delta_gain must not be negative")
    _require(float(amplification["voice_volume_gain"]) >= 0,
             "voice_volume_gain must not be negative")
    _require(float(accumulation["distance_max_cm"]) >= 0,
             "distance_max_cm must not be negative")
    _require(float(accumulation["voice_max"]) >= 0,
             "voice_max must not be negative")
    _require(float(delay["distance_seconds"]) >= 0,
             "distance delay must not be negative")
    _require(float(delay["voice_seconds"]) >= 0,
             "voice delay must not be negative")
    return config
