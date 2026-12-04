#!/usr/bin/env python3
"""Inspect or edit one axis configuration without connecting to hardware."""

import argparse
import copy
import json
import shutil
from datetime import datetime, timezone
from pathlib import Path


AXES = ("yaw", "depth", "tilt")
AXIS_HARD_ENVELOPES = {
    "yaw": (78.0, 102.0),
    "depth": (75.0, 105.0),
    "tilt": (82.0, 98.0),
}
DEFAULT_HARD_ENVELOPE = (85.0, 95.0)


def load_json(path):
    with Path(path).open("r", encoding="utf-8") as handle:
        return json.load(handle)


def find_screen(config, screen_id):
    for screen in config["screens"]:
        if screen["id"] == screen_id:
            return screen
    raise ValueError("unknown screen: " + screen_id)


def validate_axis(axis, axis_name=None):
    hard_low = float(axis["min_angle"])
    center = float(axis["center_angle"])
    hard_high = float(axis["max_angle"])
    auto_low = float(axis["auto_min_angle"])
    auto_high = float(axis["auto_max_angle"])
    envelope_low, envelope_high = AXIS_HARD_ENVELOPES.get(
        axis_name, DEFAULT_HARD_ENVELOPE
    )
    if not (
        envelope_low <= hard_low <= auto_low <= center <= auto_high <= hard_high <= envelope_high
    ):
        raise ValueError(
            "required for {}: {} <= hard-min <= auto-min <= center <= "
            "auto-max <= hard-max <= {}".format(
                axis_name or "axis", envelope_low, envelope_high
            )
        )
    if float(axis["speed_dps"]) <= 0:
        raise ValueError("speed must be positive")
    if float(axis["acceleration_dps2"]) <= 0:
        raise ValueError("acceleration must be positive")
    if int(axis["direction_sign"]) not in (-1, 1):
        raise ValueError("direction must be -1 or 1")
    if float(axis["input_gain"]) < 0 or float(axis["angle_mapping_gain"]) < 0:
        raise ValueError("input and angle mapping gains must not be negative")
    compensation = axis["mechanical_compensation"]
    if (
        float(compensation["input_gain"]) < 0
        or float(compensation["angle_gain"]) < 0
        or float(compensation["deadband_degrees"]) < 0
    ):
        raise ValueError("mechanical compensation values must not be negative")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="screen_config.json")
    subparsers = parser.add_subparsers(dest="command", required=True)

    show = subparsers.add_parser("show")
    show.add_argument("--screen", default="screen-1")
    show.add_argument("--axis", choices=AXES)

    update = subparsers.add_parser("set")
    update.add_argument("--screen", default="screen-1")
    update.add_argument("--axis", choices=AXES, required=True)
    update.add_argument("--center", type=float)
    update.add_argument("--hard-min", type=float)
    update.add_argument("--hard-max", type=float)
    update.add_argument("--auto-min", type=float)
    update.add_argument("--auto-max", type=float)
    update.add_argument("--speed", type=float)
    update.add_argument("--acceleration", type=float)
    update.add_argument("--direction", type=int, choices=(-1, 1))
    update.add_argument("--input-gain", type=float)
    update.add_argument("--angle-gain", type=float)
    update.add_argument("--compensation-enabled", choices=("true", "false"))
    update.add_argument("--compensation-input-gain", type=float)
    update.add_argument("--compensation-angle-gain", type=float)
    update.add_argument("--compensation-deadband", type=float)
    args = parser.parse_args()

    path = Path(args.config)
    config = load_json(path)
    screen = find_screen(config, args.screen)
    if args.command == "show":
        payload = screen["axes"] if args.axis is None else screen["axes"][args.axis]
        print(json.dumps(payload, ensure_ascii=False, indent=2))
        return 0

    axis = screen["axes"][args.axis]
    # Preserve nested compensation values for an accurate before/after report.
    before = copy.deepcopy(axis)
    updates = {
        "center_angle": args.center,
        "min_angle": args.hard_min,
        "max_angle": args.hard_max,
        "auto_min_angle": args.auto_min,
        "auto_max_angle": args.auto_max,
        "speed_dps": args.speed,
        "acceleration_dps2": args.acceleration,
        "direction_sign": args.direction,
        "input_gain": args.input_gain,
        "angle_mapping_gain": args.angle_gain,
    }
    for key, value in updates.items():
        if value is not None:
            axis[key] = value
    compensation_updates = {
        "enabled": (
            None
            if args.compensation_enabled is None
            else args.compensation_enabled == "true"
        ),
        "input_gain": args.compensation_input_gain,
        "angle_gain": args.compensation_angle_gain,
        "deadband_degrees": args.compensation_deadband,
    }
    for key, value in compensation_updates.items():
        if value is not None:
            axis["mechanical_compensation"][key] = value
    validate_axis(axis, args.axis)

    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    backup = path.with_name(path.name + "." + stamp + ".bak")
    shutil.copy2(path, backup)
    with path.open("w", encoding="utf-8") as handle:
        json.dump(config, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    print("Updated {} {}:".format(args.screen, args.axis))
    print("before=" + json.dumps(before, ensure_ascii=False, sort_keys=True))
    print("after =" + json.dumps(axis, ensure_ascii=False, sort_keys=True))
    print("backup=" + str(backup.resolve()))
    print("No hardware command was sent.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
