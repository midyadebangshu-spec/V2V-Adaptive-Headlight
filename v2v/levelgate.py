"""Level gate: fuse physical evidence of 'this vehicle is on another level' (flyover over road).

Sources (all optional, all placeholders [P] in v2v/params.py):
  * barometer: the other vehicle broadcasts its barometric height (Packet.elevation_m); we subtract our own.
    Per-unit offsets are NOT removed, so this is a coarse check.
  * antenna angle: two vertically spaced receive antennas give the elevation angle of the incoming signal;
    height difference = ground range x tan(angle). Only used inside `level_aoa_max_range_m`.
The map is a third source (v2v/roadmap.py). This module only combines the two physical ones; the controller
requires map AND physical agreement.

Rules:
  * each source smooths its last `level_window` samples (median) and answers SEPARATED, LEVEL or UNKNOWN;
  * physical = LEVEL if any source says LEVEL; else SEPARATED if some source says SEPARATED and the sources do
    not disagree on the side (above vs below); else UNKNOWN.
Doubt always resolves to 'not separated' (the module then dips as it would without the gate).
"""

import math
import statistics
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Optional

from .params import Params

SEPARATED, LEVEL, UNKNOWN = "separated", "level", "unknown"


@dataclass
class LevelState:
    """Per tracked vehicle: recent height-difference samples from each source."""
    baro: Deque[float] = field(default_factory=lambda: deque(maxlen=64))
    aoa: Deque[float] = field(default_factory=lambda: deque(maxlen=64))


@dataclass(frozen=True)
class LevelVerdict:
    physical: str
    baro: str
    aoa: str
    dh_baro: Optional[float]
    dh_aoa: Optional[float]


def _source(samples: Deque[float], p: Params):
    n = min(len(samples), p.level_window)
    if n < p.level_min_samples:
        return UNKNOWN, None
    m = statistics.median(list(samples)[-n:])
    if abs(m) >= p.level_sep_m:
        return SEPARATED, m
    if abs(m) <= p.level_same_m:
        return LEVEL, m
    return UNKNOWN, m


def update(state: LevelState, p: Params, own_baro: Optional[float], other_baro: Optional[float],
           aoa_deg: Optional[float], ground_range: float) -> LevelVerdict:
    """Add this packet's evidence and return the current verdict."""
    if own_baro is not None and other_baro is not None:
        state.baro.append(other_baro - own_baro)
    if aoa_deg is not None and 0.0 < ground_range <= p.level_aoa_max_range_m:
        state.aoa.append(ground_range * math.tan(math.radians(aoa_deg)))
    vb, mb = _source(state.baro, p)
    va, ma = _source(state.aoa, p)
    if LEVEL in (vb, va):
        phys = LEVEL
    elif SEPARATED in (vb, va):
        signs = {math.copysign(1.0, m) for v, m in ((vb, mb), (va, ma)) if v == SEPARATED}
        phys = SEPARATED if len(signs) == 1 else UNKNOWN
    else:
        phys = UNKNOWN
    return LevelVerdict(phys, vb, va, mb, ma)


def gate_allows(map_separated: bool, verdict: LevelVerdict, p: Params, have_sensors: bool) -> bool:
    """True = rule this vehicle out. Map must say separated; physical must agree (or, if the parameter allows,
    must at least not contradict)."""
    if not map_separated:
        return False
    if p.level_require_physical:
        return verdict.physical == SEPARATED
    return verdict.physical != LEVEL
