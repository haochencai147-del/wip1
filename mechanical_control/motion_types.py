"""Shared immutable data types used by motion, VAD and misreading modules."""

from dataclasses import dataclass


@dataclass(frozen=True)
class VoiceMeasurement:
    timestamp: float
    raw_rms: float
    dbfs: float
    probability: float
    speech_active: bool
    volume_01: float
    suppressed: bool = False
