"""V2V broadcast packet, modelled loosely on a Basic Safety Message.

Broadcast only: no pairing, no connection. The signature field is reserved for
future work (spec section 5); it is not verified here.
"""

import json
import random
from dataclasses import dataclass, asdict
from typing import Optional

SPEED_SOURCES = ("wheel", "gps")


@dataclass(frozen=True)
class Packet:
    vehicle_id: str            # rotating pseudonym
    timestamp: float           # GPS time of the fix, seconds
    lat: float
    lon: float
    speed: float               # m/s
    heading: float             # degrees clockwise from north
    yaw_rate: float = 0.0      # deg/s
    beam_high: bool = False    # SENSED actual beam state, not the intended one
    speed_source: str = "wheel"
    vehicle_height_m: float = 1.5   # for the glare model (trucks sit higher)
    elevation_m: Optional[float] = None
    signature: Optional[str] = None  # reserved, future work

    def __post_init__(self):
        if self.speed_source not in SPEED_SOURCES:
            raise ValueError(f"speed_source must be one of {SPEED_SOURCES}")
        if not (-90.0 <= self.lat <= 90.0 and -180.0 <= self.lon <= 180.0):
            raise ValueError("lat/lon out of range")
        if self.speed < 0:
            raise ValueError("speed must be non-negative")

    def to_bytes(self) -> bytes:
        return json.dumps(asdict(self), separators=(",", ":")).encode()

    @staticmethod
    def from_bytes(data: bytes) -> "Packet":
        return Packet(**json.loads(data.decode()))


class PseudonymRotator:
    """Seeded rotating vehicle ID so runs are reproducible."""

    def __init__(self, seed: int, interval_s: float = 300.0):
        self._rng = random.Random(seed)
        self._interval = interval_s
        self._current: Optional[str] = None
        self._next_rotation = float("-inf")

    def id_at(self, t: float) -> str:
        if t >= self._next_rotation:
            self._current = f"{self._rng.getrandbits(48):012x}"
            self._next_rotation = t + self._interval
        return self._current
