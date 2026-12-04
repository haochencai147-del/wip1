"""Computer-microphone speech detection using the packaged Silero VAD model."""

import math
import queue
import threading
import time

from .motion_types import VoiceMeasurement


class VoiceDependencyError(RuntimeError):
    pass


def list_audio_devices():
    try:
        import sounddevice as sd
    except ImportError as exc:
        raise VoiceDependencyError(
            "sounddevice is missing; install requirements-voice.txt"
        ) from exc
    return str(sd.query_devices())


class SileroVoiceInput:
    """Real-time 16 kHz microphone -> Silero probability + speech RMS."""

    def __init__(self, config):
        self.config = config
        self._latest = None
        self._latest_audio_block = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._queue = queue.Queue(maxsize=64)
        self._thread = None
        self._model = None
        self._torch = None
        self._numpy = None
        self._sounddevice = None
        self.error = None
        self.dropped_blocks = 0
        self.audio_status_events = 0
        self._suppress_until = 0.0

    def prepare(self):
        try:
            import numpy as np
            import sounddevice as sd
            import torch
            from silero_vad import load_silero_vad
        except ImportError as exc:
            raise VoiceDependencyError(
                "Silero microphone dependencies are missing; install "
                "requirements-voice.txt before connecting to the ESP Wi-Fi"
            ) from exc

        torch.set_num_threads(1)
        self._numpy = np
        self._sounddevice = sd
        self._torch = torch
        # The pip package contains the model, so loading works offline after
        # dependencies are installed. Torch mode avoids a second ONNX runtime.
        self._model = load_silero_vad(onnx=False)
        if hasattr(self._model, "reset_states"):
            self._model.reset_states()

        sd.check_input_settings(
            device=self.config.get("input_device"),
            channels=1,
            dtype="float32",
            samplerate=int(self.config["sample_rate"]),
        )

    def start(self):
        self.prepare()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        if not self._ready.wait(5.0):
            raise RuntimeError("microphone stream did not start in time")
        if self.error:
            raise RuntimeError("microphone stream failed: {}".format(self.error))

    def _callback(self, indata, frames, time_info, status):
        del time_info
        if status:
            self.audio_status_events += 1
        expected = int(self.config["frame_samples"])
        if frames != expected:
            self.audio_status_events += 1
            return
        block = indata[:, 0].copy()
        try:
            self._queue.put_nowait(block)
        except queue.Full:
            self.dropped_blocks += 1
            try:
                self._queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self._queue.put_nowait(block)
            except queue.Full:
                self.dropped_blocks += 1

    def _run(self):
        start_count = 0
        end_count = 0
        speech_active = False
        smoothed_volume = 0.0
        try:
            with self._sounddevice.InputStream(
                device=self.config.get("input_device"),
                samplerate=int(self.config["sample_rate"]),
                blocksize=int(self.config["frame_samples"]),
                channels=1,
                dtype="float32",
                latency=self.config.get("latency", "low"),
                callback=self._callback,
            ):
                self._ready.set()
                while not self._stop.is_set():
                    try:
                        block = self._queue.get(timeout=0.2)
                    except queue.Empty:
                        continue
                    now = time.monotonic()
                    tensor = self._torch.from_numpy(block)
                    probability = float(
                        self._model(tensor, int(self.config["sample_rate"])).item()
                    )
                    rms = float(self._numpy.sqrt(self._numpy.mean(block * block)))
                    dbfs = 20.0 * math.log10(max(rms, 1e-8))
                    above = probability >= float(self.config["vad_threshold"])
                    if above:
                        start_count += 1
                        end_count = 0
                    else:
                        end_count += 1
                        start_count = 0
                    if not speech_active and start_count >= int(self.config["speech_start_frames"]):
                        speech_active = True
                    if speech_active and end_count >= int(self.config["speech_end_frames"]):
                        speech_active = False

                    floor = float(self.config["volume_floor_dbfs"])
                    ceiling = float(self.config["volume_ceiling_dbfs"])
                    sensitivity = max(0.0, float(self.config["volume_sensitivity"]))
                    volume = (dbfs - floor) / (ceiling - floor)
                    volume = max(0.0, min(1.0, volume * sensitivity))
                    alpha = max(0.0, min(1.0, float(self.config["volume_smoothing"])))
                    smoothed_volume += alpha * (volume - smoothed_volume)
                    suppressed = now < self._suppress_until
                    measurement = VoiceMeasurement(
                        timestamp=now,
                        raw_rms=rms,
                        dbfs=dbfs,
                        probability=probability,
                        speech_active=speech_active and not suppressed,
                        volume_01=smoothed_volume,
                        suppressed=suppressed,
                    )
                    with self._lock:
                        self._latest = measurement
                        self._latest_audio_block = block.copy()
        except Exception as exc:
            self.error = exc
            self._ready.set()

    def suppress_for_servo_noise(self):
        duration = float(self.config["servo_noise_holdoff_seconds"])
        self._suppress_until = max(self._suppress_until, time.monotonic() + duration)

    def latest(self):
        with self._lock:
            return self._latest

    def latest_audio_block(self):
        """Return the newest raw 512-sample microphone frame in memory."""
        with self._lock:
            if self._latest_audio_block is None:
                return None
            return self._latest_audio_block.copy()

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
