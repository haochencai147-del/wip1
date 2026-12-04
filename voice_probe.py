#!/usr/bin/env python3
"""Finite Silero VAD microphone test; records nothing and touches no servos."""

import argparse
import time

from mechanical_control.config import load_system_config
from mechanical_control.voice import SileroVoiceInput


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="screen_config.json")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--device", help="sounddevice index or name")
    args = parser.parse_args()

    config = load_system_config(args.config)["voice_control"]
    if args.device is not None:
        try:
            config["input_device"] = int(args.device)
        except ValueError:
            config["input_device"] = args.device

    voice = SileroVoiceInput(config)
    voice.start()
    deadline = time.monotonic() + max(1.0, args.seconds)
    last_timestamp = -1.0
    frames = 0
    speech_frames = 0
    try:
        while time.monotonic() < deadline:
            measurement = voice.latest()
            if measurement is not None and measurement.timestamp != last_timestamp:
                last_timestamp = measurement.timestamp
                frames += 1
                if measurement.speech_active:
                    speech_frames += 1
                print(
                    "\rp={:.3f} speech={} rms={:.6f} dBFS={:6.1f} volume={:.3f} frames={}".format(
                        measurement.probability,
                        "YES" if measurement.speech_active else "no ",
                        measurement.raw_rms,
                        measurement.dbfs,
                        measurement.volume_01,
                        frames,
                    ),
                    end="",
                    flush=True,
                )
            time.sleep(0.01)
    finally:
        voice.close()
    print(
        "\ncomplete: frames={} speech_frames={} dropped={} audio_status_events={}".format(
            frames, speech_frames, voice.dropped_blocks, voice.audio_status_events
        )
    )
    return 0 if frames else 1


if __name__ == "__main__":
    raise SystemExit(main())
