"""Per-vehicle track bookkeeping (spec 8.1)."""

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

from .packet import Packet


@dataclass
class Track:
    vehicle_id: str
    packet: Packet              # latest ACCEPTED packet
    rx_time: float              # local time the latest accepted packet arrived
    confirm_count: int = 0      # consecutive packets satisfying the trigger
    engaged: bool = False       # this track is currently holding us dipped
    passed: bool = False        # opening observed after being engaged
    crossed_at: float = float("inf")  # estimated time of closest approach, once passed
    v_rel_last: float = 0.0     # last relative speed seen while approaching, m/s
    # FALLBACK ONLY: crossing-time estimate + allowance. Used to release when
    # packets stop arriving; while packets arrive, measured separation decides.
    release_time: float = float("inf")
    apart_since: Optional[float] = None       # backstop: diverged and far, since
    irrelevant_since: Optional[float] = None  # relevance valve: failing the oncoming test, since
    reject_streak: int = 0      # consecutive packets rejected as position jumps
    clear_logged: bool = False  # 'track_clear' decision-log event already written for this engagement
    rel_cache: Optional[tuple] = field(default=None, repr=False, compare=False)  # memo of the latest Relative
    map_state: Any = field(default=None, repr=False, compare=False)   # roadmap.MatchState (continuity), set by the controller
    map_sep_count: int = 0      # consecutive packets for which the map says 'grade separated from us'
    map_gated: bool = False     # the map has ruled this vehicle out (flyover over road), pending hysteresis
    map_gate_logged: bool = False
    level_state: Any = field(default=None, repr=False, compare=False)   # levelgate.LevelState

    def reset_engagement(self) -> None:
        self.confirm_count = 0
        self.engaged = False
        self.passed = False
        self.crossed_at = float("inf")
        self.v_rel_last = 0.0
        self.release_time = float("inf")
        self.apart_since = None
        self.irrelevant_since = None
        self.clear_logged = False


class TrackManager:
    def __init__(self):
        self._tracks: Dict[str, Track] = {}

    def get(self, vehicle_id: str) -> Optional[Track]:
        return self._tracks.get(vehicle_id)

    def update(self, packet: Packet, now: float) -> Track:
        t = self._tracks.get(packet.vehicle_id)
        if t is None:
            t = Track(packet.vehicle_id, packet, now)
            self._tracks[packet.vehicle_id] = t
        else:
            t.packet = packet
            t.rx_time = now
        return t

    def all(self) -> List[Track]:
        return list(self._tracks.values())

    def engaged(self) -> List[Track]:
        return [t for t in self._tracks.values() if t.engaged]

    def prune(self, now: float, max_age: float) -> None:
        """Drop silent tracks that are not holding us dipped."""
        for vid in [v for v, t in self._tracks.items()
                    if not t.engaged and now - t.rx_time > max_age]:
            del self._tracks[vid]
