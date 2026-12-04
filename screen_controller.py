#!/usr/bin/env python3
"""Modular three-axis controller for one or more mechanical screens."""

import argparse
from datetime import datetime, timezone
import json
import queue
import sys
import threading
import time
from pathlib import Path

from controller import DEVICE_INDEX, EspClient, EspError
from mechanical_control.config import AXES, SystemConfigError, load_system_config
from mechanical_control.motion import ScreenMotion
from mechanical_control.sensors import ArduinoSensorInput
from mechanical_control.telemetry import OscTelemetrySink, TelemetrySink
from mechanical_control.voice import (
    SileroVoiceInput,
    VoiceDependencyError,
    list_audio_devices,
)


DEFAULT_CONFIG = Path(__file__).with_name("screen_config.json")
CONTROL_VERSION = "exhibition-recovery-v1"


class SessionLogger:
    def __init__(self, requested_path=None, prefix="control-test"):
        if requested_path:
            self.path = Path(requested_path)
        else:
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            self.path = Path(__file__).with_name("logs") / (prefix + "-" + stamp + ".jsonl")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._handle = self.path.open("a", encoding="utf-8")

    def write(self, event, **fields):
        record = {
            "time_utc": datetime.now(timezone.utc).isoformat(),
            "event": event,
        }
        record.update(fields)
        self._handle.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")
        self._handle.flush()

    def close(self):
        self._handle.close()


class CommandReader(threading.Thread):
    def __init__(self, commands):
        super().__init__(daemon=True)
        self.commands = commands

    def run(self):
        for line in sys.stdin:
            self.commands.put(line.strip())


class ScreenUnit:
    def __init__(self, screen_config, system_config, dry_run, mode):
        self.config = screen_config
        self.id = screen_config["id"]
        self.recovery_config = system_config["esp_recovery"]
        self.client = EspClient(
            screen_config["esp_base_url"],
            timeout=float(self.recovery_config["request_timeout_seconds"]),
        )
        self.dry_run = dry_run
        self.automatic = False
        self.last_http = {axis["device"]: -float("inf") for axis in screen_config["axes"].values()}
        self.error = None
        self.esp_status = None
        self.recovering = False
        self.resume_automatic = False
        self.next_recovery_probe = 0.0
        self.successful_recovery_probes = 0

        if dry_run:
            initial = {
                axis["device"]: float(axis["center_angle"])
                for axis in screen_config["axes"].values()
            }
        else:
            status = self.client.status()
            self.esp_status = status
            initial = {
                device: status["a"][index]
                for device, index in DEVICE_INDEX.items()
            }
            for axis_name in AXES:
                axis = screen_config["axes"][axis_name]
                angle = initial[axis["device"]]
                if not axis["min_angle"] <= angle <= axis["max_angle"]:
                    raise RuntimeError(
                        "{} {} is {}°, outside safe range {}..{}°. No movement sent."
                        .format(
                            self.id,
                            axis_name,
                            angle,
                            axis["min_angle"],
                            axis["max_angle"],
                        )
                    )

        self.motion = ScreenMotion(
            screen_config,
            system_config["distance_control"],
            system_config["voice_control"],
            initial,
            mode=mode,
            misreading_config=system_config["misreading"],
            idle_config=system_config["idle_control"],
        )

    def hold(self):
        self.automatic = False
        self.resume_automatic = False
        self.recovering = False
        self.motion.hold()

    def _angles_from_status(self, status):
        angles = {}
        for axis_name in AXES:
            axis = self.config["axes"][axis_name]
            angle = float(status["a"][DEVICE_INDEX[axis["device"]]])
            if not float(axis["min_angle"]) <= angle <= float(axis["max_angle"]):
                raise RuntimeError(
                    "{} {} recovered at {}°, outside safe range {}..{}°"
                    .format(
                        self.id,
                        axis_name,
                        angle,
                        axis["min_angle"],
                        axis["max_angle"],
                    )
                )
            angles[axis_name] = angle
        return angles

    def _enter_recovery(self, now, error, logger):
        self.error = str(error)
        self.resume_automatic = self.automatic
        self.automatic = False
        self.motion.hold()
        self.recovering = True
        self.successful_recovery_probes = 0
        self.next_recovery_probe = now + float(
            self.recovery_config["probe_interval_seconds"]
        )
        print(
            "\n{}; {} paused and will reconnect automatically."
            .format(error, self.id)
        )
        logger.write(
            "esp_recovery_started",
            screen=self.id,
            error=str(error),
            resume_automatic=self.resume_automatic,
        )

    def attempt_recovery(self, now, logger):
        if self.dry_run or not self.recovering or now < self.next_recovery_probe:
            return False
        interval = float(self.recovery_config["probe_interval_seconds"])
        self.next_recovery_probe = now + interval
        try:
            status = self.client.status()
            angles = self._angles_from_status(status)
        except (EspError, RuntimeError) as exc:
            self.successful_recovery_probes = 0
            self.error = str(exc)
            logger.write(
                "esp_recovery_probe",
                screen=self.id,
                result="error",
                error=str(exc),
            )
            return False

        self.successful_recovery_probes += 1
        logger.write(
            "esp_recovery_probe",
            screen=self.id,
            result="ok",
            successful_probes=self.successful_recovery_probes,
            angles=angles,
        )
        required = int(self.recovery_config["successful_probes_to_resume"])
        if self.successful_recovery_probes < required:
            return False

        for axis_name, angle in angles.items():
            self.motion.current[axis_name] = angle
            self.motion.target[axis_name] = angle
            self.motion.velocity[axis_name] = 0.0
        self.esp_status = status
        self.error = None
        self.recovering = False
        self.successful_recovery_probes = 0
        self.automatic = self.resume_automatic
        self.resume_automatic = False
        print(
            "\nESP {} recovered; automatic movement {}."
            .format(self.id, "resumed" if self.automatic else "remains off")
        )
        logger.write(
            "esp_recovered",
            screen=self.id,
            automatic=self.automatic,
            angles=angles,
        )
        return True

    def send_changes(self, changed, now, minimum_interval, voice_input, logger):
        for device, angle in changed.items():
            if now - self.last_http[device] < minimum_interval:
                continue
            if self.dry_run:
                print("\nDRY {} /set?d={}&v={}".format(self.id, device, angle))
                logger.write(
                    "servo_command",
                    screen=self.id,
                    device=device,
                    angle=angle,
                    result="dry-run",
                )
            else:
                attempts = int(self.recovery_config["command_attempts"])
                delay = float(self.recovery_config["retry_delay_seconds"])
                last_error = None
                for attempt in range(1, attempts + 1):
                    try:
                        # Reuses the verified ESP /set protocol unchanged.
                        self.client.set_angle(device, angle)
                        last_error = None
                        break
                    except EspError as exc:
                        last_error = exc
                        logger.write(
                            "servo_retry",
                            screen=self.id,
                            device=device,
                            angle=angle,
                            attempt=attempt,
                            attempts=attempts,
                            error=str(exc),
                        )
                        if attempt < attempts and delay > 0:
                            time.sleep(delay)
                if last_error is not None:
                    logger.write(
                        "servo_command",
                        screen=self.id,
                        device=device,
                        angle=angle,
                        result="error",
                        attempts=attempts,
                        error=str(last_error),
                    )
                    self._enter_recovery(now, last_error, logger)
                    return
                print(
                    "\nSENT {} {}={}° result=OK attempts={}"
                    .format(self.id, device, angle, attempt)
                )
                logger.write(
                    "servo_command",
                    screen=self.id,
                    device=device,
                    angle=angle,
                    result="ok",
                    attempts=attempt,
                )
            self.last_http[device] = now
            # Only suppress the A0 input for tilt's own motor noise. Suppressing
            # after yaw/depth commands made speech invisible during movement.
            if device == self.config["axes"]["tilt"]["device"]:
                self.motion.suppress_arduino_sound(now)
            if voice_input is not None:
                voice_input.suppress_for_servo_noise()


def _selected_units(units, token):
    if token in (None, "all"):
        return list(units.values())
    if token not in units:
        raise ValueError("unknown screen: " + token)
    return [units[token]]


def print_help():
    print(
        "\nCommands:\n"
        "  enable [screen|all]              start sensor automation\n"
        "  disable [screen|all]             stop automation and hold\n"
        "  stop [screen|all]                alias for disable\n"
        "  reset <screen|all> [yaw|depth|tilt|all]  smooth reset\n"
        "  set <screen> <yaw|depth|tilt> <angle>\n"
        "  test <screen> <yaw|depth|tilt> [delta]  small manual move; default +2°\n"
        "  axis <screen> <yaw|depth|tilt|all> on|off\n"
        "  voice on|off                     enable/disable sound-to-tilt mapping\n"
        "  status                            print raw and motion state\n"
        "  help                              show commands\n"
        "  quit                              stop and exit\n"
    )


def handle_command(line, units, movement_armed, voice_state, manual_only, logger):
    words = line.lower().split()
    if not words:
        return True
    command = words[0]
    target = words[1] if len(words) > 1 else "all"
    logger.write("terminal_command", command=line)

    if command in ("quit", "q", "exit"):
        for unit in units.values():
            unit.hold()
        return False
    if command == "help":
        print_help()
        return True
    if command == "status":
        for unit in units.values():
            print("\n{} auto={} {}".format(
                unit.id, unit.automatic, json.dumps(unit.motion.snapshot(), ensure_ascii=False)
            ))
        return True
    if command in ("disable", "stop", "hold"):
        for unit in _selected_units(units, target):
            unit.hold()
        print("\nMovement held for {}.".format(target))
        return True
    if command == "enable":
        if manual_only:
            print("\nManual-only mode: automatic sensor control is locked OFF.")
            logger.write("automatic_refused", reason="manual-only mode")
            return True
        if not movement_armed:
            print("\nSafety lock active; restart with --confirm-safe.")
            return True
        for unit in _selected_units(units, target):
            unit.automatic = True
        print("\nAutomatic movement enabled for {}.".format(target))
        return True
    if command == "reset":
        if not movement_armed:
            print("\nSafety lock active; reset refused.")
            return True
        axis_name = words[2] if len(words) > 2 else "all"
        if len(words) > 3 or axis_name not in AXES + ("all",):
            raise ValueError("usage: reset <screen|all> [yaw|depth|tilt|all]")
        for unit in _selected_units(units, target):
            unit.automatic = False
            if axis_name == "all":
                unit.motion.reset_targets()
            else:
                unit.motion.set_axis_target(
                    axis_name, unit.motion.axes[axis_name]["center_angle"]
                )
        print("\nSmooth reset started for {} {}.".format(target, axis_name))
        logger.write("reset_target", screen=target, axis=axis_name)
        return True
    if command == "voice":
        if manual_only and words[1:] == ["on"]:
            print("\nManual-only mode: voice control is locked OFF.")
            logger.write("voice_refused", reason="manual-only mode")
            return True
        if len(words) != 2 or words[1] not in ("on", "off"):
            raise ValueError("usage: voice on|off")
        voice_state["enabled"] = words[1] == "on"
        print("\nVoice-to-tilt {}.".format(words[1].upper()))
        return True
    if command == "axis":
        if len(words) != 4 or words[3] not in ("on", "off"):
            raise ValueError("usage: axis <screen> <yaw|depth|tilt|all> on|off")
        screen_id, axis_name, state = words[1:]
        unit = _selected_units(units, screen_id)[0]
        axis_names = AXES if axis_name == "all" else (axis_name,)
        for name in axis_names:
            unit.motion.set_axis_automatic(name, state == "on")
        print("\n{} automatic axis {} {}.".format(screen_id, axis_name, state.upper()))
        return True
    if command == "set":
        if len(words) != 4:
            raise ValueError("usage: set <screen> <yaw|depth|tilt> <angle>")
        if not movement_armed:
            print("\nSafety lock active; manual movement refused.")
            return True
        screen_id, axis_name, angle_text = words[1:]
        unit = _selected_units(units, screen_id)[0]
        unit.automatic = False
        unit.motion.set_axis_target(axis_name, float(angle_text))
        print("\n{} {} target={:.1f}°".format(screen_id, axis_name, unit.motion.target[axis_name]))
        logger.write(
            "manual_target",
            screen=screen_id,
            axis=axis_name,
            target=unit.motion.target[axis_name],
        )
        return True
    if command == "test":
        if len(words) not in (3, 4):
            raise ValueError("usage: test <screen> <yaw|depth|tilt> [delta]")
        if not movement_armed:
            print("\nSafety lock active; servo test refused.")
            return True
        screen_id, axis_name = words[1:3]
        delta = 2.0 if len(words) == 3 else float(words[3])
        if abs(delta) > 2.0:
            raise ValueError("test delta is limited to ±2°")
        unit = _selected_units(units, screen_id)[0]
        unit.automatic = False
        destination = unit.motion.current[axis_name] + delta
        unit.motion.set_axis_target(axis_name, destination)
        print("\n{} {} small test target={:.1f}°; use reset to return.".format(
            screen_id, axis_name, unit.motion.target[axis_name]
        ))
        logger.write(
            "manual_test_target",
            screen=screen_id,
            axis=axis_name,
            delta=delta,
            target=unit.motion.target[axis_name],
        )
        return True
    raise ValueError("unknown command: " + command)


def run(args, config):
    if args.enable_auto and not (args.confirm_safe or args.dry_run):
        raise RuntimeError("--enable-auto requires --confirm-safe")
    if args.only_axis == "tilt" and args.no_voice:
        raise RuntimeError("tilt automatic test requires sound input; remove --no-voice")
    if args.duration_seconds is not None and args.duration_seconds <= 0:
        raise RuntimeError("--duration-seconds must be positive")

    if args.manual_only:
        log_prefix = "stage1-manual"
    else:
        log_prefix = "stage3-{}".format(args.mode)
    logger = SessionLogger(args.log_file, prefix=log_prefix)
    print("Session log: {}".format(logger.path.resolve()))
    logger.write(
        "session_start",
        control_version=CONTROL_VERSION,
        dry_run=args.dry_run,
        manual_only=args.manual_only,
        confirm_safe=args.confirm_safe,
        only_axis=args.only_axis,
        mode=args.mode,
        duration_seconds=args.duration_seconds,
        misreading_config=config["misreading"],
        screens=config["screens"],
        esp_recovery_config=config["esp_recovery"],
    )
    print("Controller version: {}".format(CONTROL_VERSION))
    print(
        "ESP recovery: {} attempts, probe every {:.1f}s, {} successes to resume."
        .format(
            config["esp_recovery"]["command_attempts"],
            float(config["esp_recovery"]["probe_interval_seconds"]),
            config["esp_recovery"]["successful_probes_to_resume"],
        )
    )

    if args.port:
        config["sensor_sources"][0]["port"] = args.port

    units = {}
    for screen in config["screens"]:
        if screen.get("enabled", True):
            units[screen["id"]] = ScreenUnit(
                screen, config, args.dry_run, args.mode
            )
    if not units:
        raise RuntimeError("no enabled screens")
    for unit in units.values():
        for axis_name in AXES:
            unit.motion.set_axis_automatic(
                axis_name,
                args.only_axis == "all" or axis_name == args.only_axis,
            )
    for unit in units.values():
        angles = {
            axis: unit.motion.current[axis]
            for axis in AXES
        }
        print("ESP {}: {} {} angles={}".format(
            unit.id, "SIMULATED (dry run)" if args.dry_run else "CONNECTED",
            unit.config["esp_base_url"], angles
        ))
        logger.write(
            "esp_simulated" if args.dry_run else "esp_connected",
            screen=unit.id,
            url=unit.config["esp_base_url"],
            angles=angles,
            status=unit.esp_status,
        )

    sensor_inputs = {}
    for source in config["sensor_sources"]:
        sensor = ArduinoSensorInput(source)
        sensor.start()
        sensor_inputs[source["id"]] = sensor
    for sensor in sensor_inputs.values():
        sensor.wait_ready()
        print("Sensor {}: {} @ {}".format(
            sensor.config["id"], sensor.port, sensor.config.get("baud", 115200)
        ))
        logger.write(
            "arduino_connected",
            source=sensor.config["id"],
            port=sensor.port,
            baud=sensor.config.get("baud", 115200),
        )

    voice_input = None
    voice_source = config["voice_control"].get("source", "silero")
    voice_state = {
        "enabled": config["voice_control"].get("enabled", True)
        and not args.no_voice
        and not args.manual_only
    }
    if voice_state["enabled"] and voice_source == "silero":
        voice_input = SileroVoiceInput(config["voice_control"])
        voice_input.start()
        print("Silero VAD microphone started at 16000 Hz / 512 samples.")
    elif voice_state["enabled"] and voice_source == "arduino_a0":
        calibration = config["voice_control"]["arduino_a0"]["calibration_seconds"]
        print(
            "Arduino A0 sound-to-tilt enabled; keep quiet for {:.1f}s calibration."
            .format(float(calibration))
        )
    else:
        print("Voice-to-tilt is disabled; tilt will hold unless controlled manually.")

    movement_armed = bool(args.confirm_safe or args.dry_run)
    for unit in units.values():
        unit.automatic = bool(args.enable_auto and movement_armed and not args.manual_only)
    telemetry = TelemetrySink()
    if args.osc:
        source_id = next(iter(units.values())).config["sensor_source"]
        try:
            telemetry = OscTelemetrySink(source_id, logger)
            print("OSC: sending raw sensor {} to 127.0.0.1:7000 (UDP).".format(source_id))
            logger.write("osc_started", source=source_id, host="127.0.0.1", port=7000)
        except OSError as exc:
            print("OSC output unavailable: {}".format(exc), file=sys.stderr)
            logger.write("osc_error", error=str(exc))
    commands = queue.Queue()
    CommandReader(commands).start()
    print_help()
    display_mode = "MANUAL ONLY" if args.manual_only else args.mode.upper()
    print("Movement safety: {}. Automatic: {}. Mode: {}.".format(
        "DRY RUN (no ESP writes)" if args.dry_run else ("ARMED" if movement_armed else "LOCKED"),
        "ON" if args.enable_auto and not args.manual_only else "OFF",
        display_mode,
    ))
    print("Automatic axes: {} (other axes are held).".format(args.only_axis))
    if args.duration_seconds is not None:
        print("Automatic stop after {:.0f} seconds.".format(args.duration_seconds))

    last_sensor_sequence = {source_id: 0 for source_id in sensor_inputs}
    last_voice_timestamp = -1.0
    latest_samples = {source_id: None for source_id in sensor_inputs}
    announced_sources = set()
    last_tick = time.monotonic()
    last_print = 0.0
    last_log = 0.0
    running = True
    run_started = time.monotonic()
    try:
        while running:
            now = time.monotonic()
            for unit in units.values():
                unit.attempt_recovery(now, logger)
            if (
                args.duration_seconds is not None
                and now - run_started >= args.duration_seconds
            ):
                print("\nConfigured duration reached; stopping safely.")
                logger.write(
                    "duration_complete", seconds=args.duration_seconds
                )
                running = False
                continue
            while True:
                try:
                    command = commands.get_nowait()
                except queue.Empty:
                    break
                try:
                    running = handle_command(
                        command,
                        units,
                        movement_armed,
                        voice_state,
                        args.manual_only,
                        logger,
                    )
                except (ValueError, KeyError) as exc:
                    print("\nCommand error: {}".format(exc))
                if not running:
                    break

            for source_id, sensor in sensor_inputs.items():
                if sensor.error:
                    raise RuntimeError("sensor {} stopped: {}".format(source_id, sensor.error))
                sample = sensor.latest()
                if sample is None or sample.sequence == last_sensor_sequence[source_id]:
                    continue
                last_sensor_sequence[source_id] = sample.sequence
                latest_samples[source_id] = sample
                telemetry.publish_sample(source_id, sample)
                if args.manual_only and source_id not in announced_sources:
                    print(
                        "\nArduino {} data: OK distance={:.2f}cm A0={}."
                        .format(
                            source_id,
                            sample.raw_distance_cm,
                            sample.raw_sound_level,
                        )
                    )
                    print("Manual command input ready; type status and press Return.")
                    logger.write(
                        "arduino_first_sample",
                        source=source_id,
                        raw_distance_cm=sample.raw_distance_cm,
                        raw_sound_level=sample.raw_sound_level,
                    )
                    announced_sources.add(source_id)
                for unit in units.values():
                    if unit.config["sensor_source"] == source_id:
                        unit.motion.observe_distance(
                            sample.raw_distance_cm, sample.timestamp, unit.automatic
                        )
                        unit.motion.observe_arduino_sound(
                            sample.raw_sound_level,
                            sample.timestamp,
                            unit.automatic and voice_state["enabled"],
                        )

            if voice_input is not None:
                if voice_input.error:
                    print("\nVoice input stopped: {}. Tilt is now held.".format(voice_input.error))
                    voice_state["enabled"] = False
                    voice_input.error = None
                measurement = voice_input.latest()
                if measurement is not None and measurement.timestamp != last_voice_timestamp:
                    last_voice_timestamp = measurement.timestamp
                    telemetry.publish_audio(
                        voice_input.latest_audio_block(), measurement.timestamp
                    )
                    for unit in units.values():
                        unit.motion.observe_voice(
                            measurement,
                            now,
                            unit.automatic and voice_state["enabled"],
                        )

            for unit in units.values():
                unit.motion.update_idle(now, unit.automatic)

            elapsed = now - last_tick
            last_tick = now
            if movement_armed:
                for unit in units.values():
                    changed = unit.motion.advance(elapsed)
                    unit.send_changes(
                        changed,
                        now,
                        float(config["http_min_interval_seconds"]),
                        voice_input,
                        logger,
                    )

            for unit in units.values():
                sample = latest_samples[unit.config["sensor_source"]]
                payload = unit.motion.snapshot()
                payload.update({
                    "timestamp": now,
                    "raw_distance_cm": None if sample is None else sample.raw_distance_cm,
                    "raw_sound_level": None if sample is None else sample.raw_sound_level,
                })
                telemetry.publish(payload)
                if now - last_log >= 0.5:
                    logger.write("snapshot", **payload)

            if now - last_log >= 0.5:
                last_log = now

            # Continuous carriage-return output makes typed commands appear
            # invisible in VS Code's terminal. Manual-only mode therefore
            # stays quiet between commands while JSONL snapshots continue.
            if not args.manual_only and now - last_print >= 0.25:
                lines = []
                for unit in units.values():
                    sample = latest_samples[unit.config["sensor_source"]]
                    voice = unit.motion.last_voice
                    if voice_source == "arduino_a0":
                        voice_label = "SOUND" if unit.motion.sound_active else "no"
                        voice_probability = "-"
                        voice_dbfs = "-"
                        voice_volume = "{:.2f}".format(unit.motion.sound_volume)
                    else:
                        voice_label = "-" if voice is None else ("VOICE" if voice.speech_active else "no")
                        voice_probability = "-" if voice is None else "{:.2f}".format(voice.probability)
                        voice_dbfs = "-" if voice is None else "{:.1f}".format(voice.dbfs)
                        voice_volume = "-" if voice is None else "{:.2f}".format(voice.volume_01)
                    misreading = unit.motion.misreading.snapshot()
                    gear_before = unit.motion.pre_compensation_target["depth"]
                    gear_after = unit.motion.compensated_target["depth"]
                    current = "/".join(
                        "{}:{:.0f}->{:.0f}".format(
                            axis, unit.motion.current[axis], unit.motion.target[axis]
                        )
                        for axis in AXES
                    )
                    lines.append(
                        "{} mode={} raw={}cm A0={} A0Δ={:.1f} present={} idle={} filtered={} mis={} "
                        "Δ={:+.1f}/{:+.1f}cm acc={:+.2f} "
                        "VAD={} p={} dBFS={} vol={}/{} gear={}/{} {} auto={}".format(
                            unit.id,
                            args.mode,
                            "-" if sample is None else "{:.2f}".format(sample.raw_distance_cm),
                            "-" if sample is None else sample.raw_sound_level,
                            unit.motion.sound_delta,
                            "yes" if unit.motion.person_present else "no",
                            "ON" if unit.motion.idle_active else "off",
                            "-" if unit.motion.filtered_distance is None else "{:.2f}".format(unit.motion.filtered_distance),
                            "-" if unit.motion.interpreted_distance is None else "{:.2f}".format(unit.motion.interpreted_distance),
                            unit.motion.distance_delta,
                            unit.motion.interpreted_distance_delta,
                            misreading["distance_accumulated_error"],
                            voice_label,
                            voice_probability,
                            voice_dbfs,
                            voice_volume,
                            "-" if misreading["misread_voice_volume"] is None else "{:.2f}".format(misreading["misread_voice_volume"]),
                            "-" if gear_before is None else "{:.2f}".format(gear_before),
                            "-" if gear_after is None else "{:.2f}".format(gear_after),
                            current,
                            (
                                "RECOVERING"
                                if unit.recovering
                                else ("ON" if unit.automatic else "OFF")
                            ),
                        )
                    )
                print("\r" + " | ".join(lines) + "   ", end="", flush=True)
                last_print = now
            time.sleep(0.01)
    finally:
        for unit in units.values():
            unit.hold()
        for sensor in sensor_inputs.values():
            sensor.close()
        if voice_input is not None:
            voice_input.close()
        telemetry.close()
        logger.write("session_stop")
        logger.close()
        print("\nStopped. Absolute servo targets are held at their last sent angles.")
        print("Log saved: {}".format(logger.path.resolve()))
    return 0


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--port", help="override first Arduino serial port")
    parser.add_argument("--dry-run", action="store_true", help="never send ESP /set requests")
    parser.add_argument(
        "--osc", action="store_true",
        help="send first enabled screen's raw sensor data to local OSC UDP port 7000",
    )
    parser.add_argument("--confirm-safe", action="store_true")
    parser.add_argument("--enable-auto", action="store_true")
    parser.add_argument(
        "--mode",
        choices=("normal", "misreading"),
        default="normal",
        help="normal bypasses all error mechanisms; misreading applies them",
    )
    parser.add_argument(
        "--duration-seconds",
        type=float,
        help="stop automatically after this many seconds (e.g. 900)",
    )
    parser.add_argument(
        "--only-axis",
        choices=("yaw", "depth", "tilt", "all"),
        default="all",
        help="allow automatic control only on this axis",
    )
    parser.add_argument(
        "--no-voice",
        action="store_true",
        help="hold tilt and disable the configured sound input",
    )
    parser.add_argument(
        "--manual-only",
        action="store_true",
        help="lock automatic distance and voice control off",
    )
    parser.add_argument(
        "--log-file",
        help="JSONL path; default is selected automatically by mode",
    )
    parser.add_argument("--list-audio-devices", action="store_true")
    parser.add_argument("--check-config", action="store_true")
    return parser


def main():
    args = build_parser().parse_args()
    try:
        if args.list_audio_devices:
            print(list_audio_devices())
            return 0
        config = load_system_config(args.config)
        if args.check_config:
            print("Configuration OK: {} screen(s), {} sensor source(s)".format(
                len(config["screens"]), len(config["sensor_sources"])
            ))
            return 0
        return run(args, config)
    except KeyboardInterrupt:
        return 0
    except (
        SystemConfigError,
        VoiceDependencyError,
        EspError,
        RuntimeError,
        OSError,
    ) as exc:
        print("\nERROR: {}".format(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
