#!/usr/bin/env python3
"""Read a finite number of Arduino sensor lines without touching ESP32."""

import argparse
import statistics
import sys
import time

import serial

from controller import parse_sensor_line


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--samples", type=int, default=20)
    args = parser.parse_args()

    values = []
    errors = []
    with serial.Serial(args.port, args.baud, timeout=1.0) as connection:
        # Opening a Mega serial port resets the board. Allow setup() to run.
        time.sleep(2.0)
        connection.reset_input_buffer()
        for _ in range(args.samples):
            raw = connection.readline()
            if not raw:
                errors.append("timeout")
                continue
            try:
                values.append(parse_sensor_line(raw.decode("utf-8")))
            except (UnicodeDecodeError, ValueError) as exc:
                errors.append("{!r}: {}".format(raw[:80], exc))

    print("valid_samples={} errors={}".format(len(values), len(errors)))
    for distance, sound in values:
        print("{:.2f},{}".format(distance, sound))
    if not values:
        for error in errors:
            print(error, file=sys.stderr)
        return 1

    distances = [item[0] for item in values]
    sounds = [item[1] for item in values]
    print(
        "distance min={:.2f} median={:.2f} max={:.2f} cm".format(
            min(distances), statistics.median(distances), max(distances)
        )
    )
    print(
        "sound    min={} median={:.1f} max={}".format(
            min(sounds), statistics.median(sounds), max(sounds)
        )
    )
    if errors:
        print("parse/time-out errors:")
        for error in errors:
            print("  " + error)
    return 0


if __name__ == "__main__":
    sys.exit(main())
