"""Telemetry storage and optional local OSC sensor output."""

import math
import socket
import sys
import time

from controller import osc_message


class TelemetrySink:
    """Keep the latest telemetry without network I/O."""

    def __init__(self):
        self.latest = {}
        self.latest_audio = None

    def publish(self, payload):
        self.latest[payload["screen_id"]] = dict(payload)

    def publish_audio(self, samples, timestamp):
        if samples is not None:
            self.latest_audio = {
                "timestamp": timestamp,
                "samples": samples.copy(),
            }

    def publish_sample(self, source_id, sample):
        pass

    def close(self):
        pass


class OscTelemetrySink(TelemetrySink):
    """Send new raw samples from one source to the local TD OSC receiver."""

    def __init__(self, source_id, logger, port=7000):
        super().__init__()
        self.source_id = source_id
        self.logger = logger
        self.target = ("127.0.0.1", port)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.setblocking(False)
        except OSError:
            self.socket.close()
            raise
        self.last_error_time = -float("inf")

    def _report_error(self, message):
        now = time.monotonic()
        if now - self.last_error_time >= 5.0:
            print("\nOSC output error: {}".format(message), file=sys.stderr)
            self.logger.write("osc_error", error=str(message))
            self.last_error_time = now

    def publish_sample(self, source_id, sample):
        if source_id != self.source_id:
            return
        distance = sample.raw_distance_cm
        sound = sample.raw_sound_level
        if not math.isfinite(distance) or abs(distance) > 3.4028234663852886e38:
            self._report_error("raw distance cannot be encoded as an OSC float")
            return
        if not -(2 ** 31) <= sound < 2 ** 31:
            self._report_error("raw sound cannot be encoded as an OSC integer")
            return
        messages = (
            ("/esp/distance_raw", float(distance)),
            ("/esp/sound", int(sound)),
        )
        for message in messages:
            try:
                self.socket.sendto(osc_message(*message), self.target)
            except OSError as exc:
                self._report_error(exc)

    def close(self):
        self.socket.close()
