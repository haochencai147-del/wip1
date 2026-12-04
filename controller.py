#!/usr/bin/env python3
"""Arduino sensors -> ESP32 servos + TouchDesigner OSC.

Designed for Python 3.9+.  HTTP and OSC use only the standard library;
pyserial is the sole third-party runtime dependency.
"""

import argparse
import json
import math
import queue
import socket
import statistics
import struct
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from collections import deque
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None


DEVICES = ("arm_big", "arm_small", "gripper")
DEVICE_INDEX = {name: index for index, name in enumerate(DEVICES)}
DEFAULT_CONFIG = Path(__file__).with_name("config.json")


class ConfigError(ValueError):
    pass


class EspError(RuntimeError):
    pass


def load_config(path):
    with Path(path).open("r", encoding="utf-8") as handle:
        config = json.load(handle)
    limits = config["servo"]["limits"]
    centers = config["servo"]["centers"]
    for device in DEVICES:
        low, high = limits[device]
        center = centers[device]
        if not (0 <= low <= center <= high <= 180):
            raise ConfigError(
                "Invalid center/limits for {}: {} / {}".format(
                    device, center, limits[device]
                )
            )
    if config["distance"]["channel"] not in DEVICES:
        raise ConfigError("Unknown distance servo channel")
    for channel in config["sound"]["channels"]:
        if channel not in DEVICES:
            raise ConfigError("Unknown sound servo channel: " + channel)
    return config


class EspClient:
    def __init__(self, base_url, timeout=1.0):
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout

    def _get(self, path, params=None, expect_json=False):
        query = ""
        if params:
            query = "?" + urllib.parse.urlencode(params)
        url = self.base_url + path + query
        try:
            with urllib.request.urlopen(url, timeout=self.timeout) as response:
                body = response.read()
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            raise EspError("ESP32 request failed: {} ({})".format(url, exc))
        if expect_json:
            try:
                return json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                raise EspError("Invalid JSON from {}: {}".format(url, exc))
        return body

    def status(self):
        data = self._get("/status", expect_json=True)
        angles = data.get("a")
        if not isinstance(angles, list) or len(angles) != 3:
            raise EspError("Unexpected /status payload: {!r}".format(data))
        data["a"] = [int(round(float(value))) for value in angles]
        return data

    def set_angle(self, device, angle):
        if device not in DEVICES:
            raise ValueError("Unknown ESP32 servo channel: " + device)
        value = int(round(angle))
        if not 0 <= value <= 180:
            raise ValueError("Angle outside ESP32 range: {}".format(value))
        self._get("/set", {"d": device, "v": value})


def parse_sensor_line(line):
    parts = line.strip().split(",")
    if len(parts) != 2:
        raise ValueError("expected distance,soundLevel")
    distance = float(parts[0])
    sound = int(parts[1])
    if not math.isfinite(distance):
        raise ValueError("distance is not finite")
    return distance, sound


def serial_candidates():
    if list_ports is None:
        return []
    ranked = []
    arduino_vids = {0x2341, 0x2A03}
    for port in list_ports.comports():
        text = "{} {} {}".format(
            port.device, port.description or "", port.manufacturer or ""
        ).lower()
        score = 0
        if port.vid in arduino_vids:
            score += 100
        if "arduino" in text or "mega 2560" in text:
            score += 50
        if "usbmodem" in text:
            score += 20
        if "usbserial" in text:
            score += 10
        ranked.append((score, port.device, port.description or "unknown"))
    return sorted(ranked, key=lambda item: (-item[0], item[1]))


def choose_serial_port(requested):
    if requested != "auto":
        return requested
    candidates = serial_candidates()
    if not candidates:
        raise RuntimeError("No serial ports found. Connect Arduino or pass --port.")
    best = candidates[0]
    if best[0] == 0 and len(candidates) > 1:
        listing = ", ".join(item[1] for item in candidates)
        raise RuntimeError("Cannot identify Arduino safely. Use --port from: " + listing)
    return best[1]


def osc_pad(raw):
    return raw + (b"\0" * ((-len(raw)) % 4))


def osc_string(value):
    return osc_pad(value.encode("utf-8") + b"\0")


def osc_message(address, *values):
    tags = [","]
    payload = []
    for value in values:
        if isinstance(value, bool):
            tags.append("T" if value else "F")
        elif isinstance(value, int):
            tags.append("i")
            payload.append(struct.pack(">i", value))
        elif isinstance(value, float):
            tags.append("f")
            payload.append(struct.pack(">f", value))
        elif isinstance(value, str):
            tags.append("s")
            payload.append(osc_string(value))
        else:
            raise TypeError("Unsupported OSC value: {!r}".format(value))
    return osc_string(address) + osc_string("".join(tags)) + b"".join(payload)


class OscSender:
    def __init__(self, host, port, enabled=True):
        self.enabled = enabled
        self.target = (host, int(port))
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send_sample(self, distance, sound, distance_state, sound_delta):
        if not self.enabled:
            return
        messages = (
            ("/esp/distance", float(distance)),
            ("/esp/sound", int(sound)),
            ("/esp/distance_state", distance_state),
            ("/esp/sound_delta", float(sound_delta)),
            ("/esp/sensors", float(distance), int(sound)),
        )
        for message in messages:
            self.socket.sendto(osc_message(*message), self.target)


class MotionLogic:
    def __init__(self, config, initial_angles=None):
        self.config = config
        active_devices = [config["distance"]["channel"]]
        if config["sound"].get("enabled", True):
            active_devices.extend(config["sound"]["channels"])
        # Preserve protocol order and remove duplicates. Only these channels
        # may ever produce automatic /set requests.
        self.active_devices = tuple(
            device for device in DEVICES if device in set(active_devices)
        )
        centers = config["servo"]["centers"]
        self.current = {
            device: float((initial_angles or {}).get(device, centers[device]))
            for device in DEVICES
        }
        self.target = dict(self.current)
        window = int(config["distance"]["median_window"])
        self.distance_window = deque(maxlen=max(1, window))
        self.distance_state = "unknown"
        self.sound_baseline = None
        self.sound_delta = 0.0
        self.started_at = time.monotonic()
        self.last_distance_action = -float("inf")
        self.last_sound_action = -float("inf")
        self.sound_direction = False

    def clamp(self, device, angle):
        low, high = self.config["servo"]["limits"][device]
        return max(float(low), min(float(high), float(angle)))

    def set_target(self, device, angle):
        self.target[device] = self.clamp(device, angle)

    def hold(self):
        self.target = dict(self.current)

    def _handle_distance(self, distance, now, enabled):
        settings = self.config["distance"]
        # An invalid reading must not reuse the previous median or cause a
        # state transition.  It is still forwarded to the terminal/OSC as raw
        # evidence, but it cannot move a servo.
        if not settings["valid_min_cm"] <= distance <= settings["valid_max_cm"]:
            return None
        self.distance_window.append(distance)
        filtered = statistics.median(self.distance_window)
        next_state = self.distance_state
        if filtered <= settings["enter_cm"]:
            next_state = "near"
        elif filtered >= settings["leave_cm"]:
            next_state = "far"
        changed = next_state != self.distance_state and next_state != "unknown"
        self.distance_state = next_state
        cooled = now - self.last_distance_action >= settings["cooldown_seconds"]
        if changed and cooled and enabled:
            angle_key = "left_angle" if next_state == "near" else "right_angle"
            self.set_target(settings["channel"], settings[angle_key])
            self.last_distance_action = now
        return filtered

    def _handle_sound(self, sound, now, enabled):
        settings = self.config["sound"]
        if not settings.get("enabled", True):
            self.sound_delta = 0.0
            return
        if self.sound_baseline is None:
            self.sound_baseline = float(sound)
        polarity = settings.get("polarity", "positive")
        raw_delta = float(sound) - self.sound_baseline
        self.sound_delta = abs(raw_delta) if polarity == "absolute" else raw_delta

        calibrating = now - self.started_at < settings["calibration_seconds"]
        quiet_enough = self.sound_delta < settings["ordinary_delta"]
        if calibrating or quiet_enough:
            alpha = float(settings["baseline_alpha"])
            self.sound_baseline += alpha * (float(sound) - self.sound_baseline)

        cooled = now - self.last_sound_action >= settings["cooldown_seconds"]
        if calibrating or not cooled or not enabled:
            return
        pose_name = None
        if self.sound_delta >= settings["strong_delta"]:
            pose_name = "vertical"
        elif self.sound_delta >= settings["ordinary_delta"]:
            self.sound_direction = not self.sound_direction
            pose_name = "forward" if self.sound_direction else "backward"
        if pose_name:
            centers = self.config["servo"]["centers"]
            for device, offset in settings["poses"][pose_name].items():
                self.set_target(device, centers[device] + offset)
            self.last_sound_action = now

    def observe(self, distance, sound, now, enabled):
        filtered = self._handle_distance(distance, now, enabled)
        self._handle_sound(sound, now, enabled)
        return filtered

    def advance(self, elapsed):
        changed = {}
        speeds = self.config["servo"]["degrees_per_second"]
        for device in self.active_devices:
            before = self.current[device]
            goal = self.target[device]
            step = max(0.0, float(speeds[device]) * elapsed)
            if abs(goal - before) <= step:
                after = goal
            else:
                after = before + math.copysign(step, goal - before)
            self.current[device] = self.clamp(device, after)
            if int(round(before)) != int(round(self.current[device])):
                changed[device] = int(round(self.current[device]))
        return changed


class CommandReader(threading.Thread):
    def __init__(self, command_queue):
        super().__init__(daemon=True)
        self.command_queue = command_queue

    def run(self):
        for line in sys.stdin:
            self.command_queue.put(line.strip().lower())


def show_ports():
    candidates = serial_candidates()
    if not candidates:
        print("No serial ports found.")
        return 1
    for score, device, description in candidates:
        print("{:<28} score={:<3} {}".format(device, score, description))
    return 0


def print_status(client):
    status = client.status()
    print(json.dumps(status, ensure_ascii=False, indent=2))
    print("Channels: 0=arm_big, 1=arm_small, 2=gripper")
    return 0


def test_servo(client, config, device, delta, confirm_safe):
    if not confirm_safe:
        raise RuntimeError("Refusing movement: add --confirm-safe after checking mechanics.")
    if device not in DEVICES:
        raise RuntimeError("Unknown device: " + device)
    status = client.status()
    start = int(status["a"][DEVICE_INDEX[device]])
    low, high = config["servo"]["limits"][device]
    destination = start + int(delta)
    if not low <= start <= high:
        raise RuntimeError(
            "Current {} angle {} is outside configured safe limits {}. No movement sent.".format(
                device, start, [low, high]
            )
        )
    if not low <= destination <= high:
        raise RuntimeError("Test destination is outside configured safe limits.")
    print("Testing {}: {} -> {} -> {}".format(device, start, destination, start))
    path_out = range(start + (1 if delta > 0 else -1), destination + (1 if delta > 0 else -1), 1 if delta > 0 else -1)
    for angle in path_out:
        client.set_angle(device, angle)
        time.sleep(0.25)
    time.sleep(1.0)
    for angle in range(destination - (1 if delta > 0 else -1), start - (1 if delta > 0 else -1), -(1 if delta > 0 else -1)):
        client.set_angle(device, angle)
        time.sleep(0.25)
    print("Test complete; returned to {} degrees.".format(start))
    return 0


def run_controller(args, config):
    if serial is None:
        raise RuntimeError("pyserial is not installed; use .venv/bin/python.")
    port = choose_serial_port(args.port or config["serial"]["port"])
    client = EspClient(args.esp_url or config["esp_base_url"])
    if args.dry_run:
        initial = dict(config["servo"]["centers"])
        print("DRY RUN: no ESP32 movement requests will be sent.")
    else:
        status = client.status()
        initial = {device: status["a"][index] for index, device in enumerate(DEVICES)}
        print("ESP32 angles: " + str(initial))
        active_devices = [config["distance"]["channel"]]
        if config["sound"].get("enabled", True):
            active_devices.extend(config["sound"]["channels"])
        for device in set(active_devices):
            low, high = config["servo"]["limits"][device]
            if not low <= initial[device] <= high:
                raise RuntimeError(
                    "Current {} angle {} is outside configured safe limits {}. "
                    "No movement sent; first correct the center/limits or use the webpage."
                    .format(device, initial[device], [low, high])
                )

    logic = MotionLogic(config, initial)
    osc_config = config["osc"]
    osc = OscSender(osc_config["host"], osc_config["port"], osc_config["enabled"])
    command_queue = queue.Queue()
    CommandReader(command_queue).start()
    enabled = bool(args.enable_auto and args.confirm_safe)
    if args.enable_auto and not args.confirm_safe:
        raise RuntimeError("--enable-auto requires --confirm-safe")
    print("Serial: {} @ {}".format(port, config["serial"]["baud"]))
    print("Commands: enable | disable | hold | status | quit")
    print("Automatic movement is {}.".format("ENABLED" if enabled else "DISABLED"))

    last_tick = time.monotonic()
    last_http = {device: -float("inf") for device in DEVICES}
    last_print = 0.0
    bad_lines = 0
    running = True
    with serial.Serial(
        port,
        config["serial"]["baud"],
        timeout=config["serial"]["timeout_seconds"],
    ) as connection:
        time.sleep(1.5)
        connection.reset_input_buffer()
        while running:
            now = time.monotonic()
            while True:
                try:
                    command = command_queue.get_nowait()
                except queue.Empty:
                    break
                if command == "enable":
                    if args.confirm_safe:
                        enabled = True
                        print("\nAutomatic movement ENABLED.")
                    else:
                        print("\nSafety lock active. Restart with --confirm-safe.")
                elif command in ("disable", "hold"):
                    enabled = False
                    logic.hold()
                    print("\nAutomatic movement DISABLED; current targets held.")
                elif command == "status":
                    print("\ncurrent={} target={} state={}".format(
                        logic.current, logic.target, logic.distance_state
                    ))
                elif command in ("quit", "q", "exit"):
                    enabled = False
                    logic.hold()
                    running = False
                elif command:
                    print("\nUnknown command: " + command)

            raw = connection.readline()
            if not raw:
                continue
            try:
                line = raw.decode("utf-8", errors="strict")
                distance, sound = parse_sensor_line(line)
            except (UnicodeDecodeError, ValueError) as exc:
                bad_lines += 1
                if bad_lines <= 5 or bad_lines % 50 == 0:
                    print("\nIgnored serial line: {} ({})".format(raw[:80], exc))
                continue

            filtered = logic.observe(distance, sound, now, enabled)
            elapsed = max(0.0, min(0.5, now - last_tick))
            last_tick = now
            changed = logic.advance(elapsed) if enabled else {}
            minimum = config["servo"]["http_min_interval_seconds"]
            for device, angle in changed.items():
                if now - last_http[device] < minimum:
                    continue
                if args.dry_run:
                    print("\nDRY /set?d={}&v={}".format(device, angle))
                else:
                    try:
                        client.set_angle(device, angle)
                    except EspError as exc:
                        enabled = False
                        logic.hold()
                        print("\n{}\nAutomatic movement disabled.".format(exc))
                last_http[device] = now

            try:
                osc.send_sample(
                    filtered if filtered is not None else distance,
                    sound,
                    logic.distance_state,
                    logic.sound_delta,
                )
            except OSError as exc:
                print("\nOSC send warning: " + str(exc))

            if now - last_print >= 0.2:
                targets = "/".join(
                    "{}:{:.0f}->{:.0f}".format(name, logic.current[name], logic.target[name])
                    for name in DEVICES
                )
                print(
                    "\rdistance={:7.2f}cm filtered={:7} sound={:4d} delta={:7.1f} {} auto={}   ".format(
                        distance,
                        "-" if filtered is None else "{:.2f}".format(filtered),
                        sound,
                        logic.sound_delta,
                        targets,
                        "ON" if enabled else "OFF",
                    ),
                    end="",
                    flush=True,
                )
                last_print = now
    print("\nStopped. ESP32 retains its last commanded angles.")
    return 0


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--esp-url", help="override ESP32 base URL")
    subparsers = parser.add_subparsers(dest="command", required=True)

    subparsers.add_parser("ports", help="list detected serial ports")
    subparsers.add_parser("status", help="read ESP32 status (no movement)")

    test = subparsers.add_parser("test-servo", help="small reversible movement test")
    test.add_argument("--device", choices=DEVICES, required=True)
    test.add_argument("--delta", type=int, default=2)
    test.add_argument("--confirm-safe", action="store_true")

    run = subparsers.add_parser("run", help="run serial, motion logic and OSC")
    run.add_argument("--port", help="serial port path or auto")
    run.add_argument("--dry-run", action="store_true", help="never write to ESP32")
    run.add_argument("--confirm-safe", action="store_true")
    run.add_argument("--enable-auto", action="store_true")
    return parser


def main():
    args = build_parser().parse_args()
    try:
        config = load_config(args.config)
        client = EspClient(args.esp_url or config["esp_base_url"])
        if args.command == "ports":
            return show_ports()
        if args.command == "status":
            return print_status(client)
        if args.command == "test-servo":
            return test_servo(client, config, args.device, args.delta, args.confirm_safe)
        if args.command == "run":
            return run_controller(args, config)
    except (ConfigError, EspError, RuntimeError, OSError, KeyboardInterrupt) as exc:
        print("\nERROR: {}".format(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
