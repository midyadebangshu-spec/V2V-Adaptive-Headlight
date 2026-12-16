"""Road map layer: a plain road graph (from OpenStreetMap, built in sim/osmnet.py), a stateful
map matcher, and the vertical-level logic (flyover over road). No SUMO, no file or network access.

Why a stateful matcher: two roads stacked on the same alignment (a flyover over a road) cannot be told
apart by position alone within GPS error. A vehicle is matched to the way it was on a moment ago, or to a
way connected to it; jumping to an unconnected way costs a penalty (HMM-lite). When even that cannot
separate the candidates (small score margin) the match is reported as AMBIGUOUS and the caller must fall
back to the geometric rule. The map may only ever remove a false dip it is sure about; it must never
cause a missed one.

All numbers are placeholders [P] in v2v/params.py.
"""

import math
from collections import defaultdict
from dataclasses import dataclass
from typing import Dict, List, Optional, Set, Tuple

from .geometry import heading_diff, latlon_to_local
from .params import Params

CELL = 50.0   # m, spatial index cell


@dataclass(frozen=True)
class Way:
    id: str
    hw: str
    oneway: bool
    level: int
    name: str
    pts: Tuple[Tuple[float, float], ...]
    nodes: frozenset


@dataclass
class MatchState:
    """Per vehicle: the way it was matched to last time (continuity)."""
    way_id: Optional[str] = None


@dataclass(frozen=True)
class MapMatch:
    way_id: str
    level: int
    dist: float            # m from the way
    margin: float          # score gap to the best candidate on a DIFFERENT level (inf if none)
    along: float           # m along the way from its first node
    forward: Optional[bool]  # travelling with the way's digitised direction (None if unknown)


class RoadGraph:
    def __init__(self, data: dict):
        self._data = data
        self.lat0, self.lon0 = data["lat0"], data["lon0"]
        self.ways: Dict[str, Way] = {}
        self._cells: Dict[Tuple[int, int], List[Tuple[str, int]]] = defaultdict(list)
        by_node: Dict[str, List[str]] = defaultdict(list)
        for w in data["ways"]:
            way = Way(w["id"], w["hw"], bool(w["oneway"]), int(w["level"]), w.get("name", ""),
                      tuple((float(x), float(y)) for x, y in w["pts"]), frozenset(w["nodes"]))
            self.ways[way.id] = way
            for n in way.nodes:
                by_node[n].append(way.id)
            for i in range(len(way.pts) - 1):
                (x0, y0), (x1, y1) = way.pts[i], way.pts[i + 1]
                for cx in range(int(min(x0, x1) // CELL) - 1, int(max(x0, x1) // CELL) + 2):
                    for cy in range(int(min(y0, y1) // CELL) - 1, int(max(y0, y1) // CELL) + 2):
                        self._cells[(cx, cy)].append((way.id, i))
        self._adj: Dict[str, Set[str]] = defaultdict(set)
        for ids in by_node.values():
            for a in ids:
                self._adj[a].update(b for b in ids if b != a)

    def shifted(self, dx: float, dy: float) -> "RoadGraph":
        """A copy with every point moved by (dx, dy) metres: the module's map being out of register with the
        world (a map error). Used by the simulator to test how much error the matching tolerates."""
        d = dict(self._data)
        d["ways"] = [dict(w, pts=[[x + dx, y + dy] for x, y in w["pts"]]) for w in self._data["ways"]]
        return RoadGraph(d)

    def adjacent(self, a: str, b: str) -> bool:
        """Same way, or two ways that share an OSM node (a junction, a ramp joining a road)."""
        return a == b or b in self._adj.get(a, ())

    # --------------------------------------------------------------- matching
    def _candidates(self, x: float, y: float, heading: Optional[float], radius: float):
        best: Dict[str, tuple] = {}
        cx, cy = int(x // CELL), int(y // CELL)
        seen = set()
        for gx in range(cx - 1, cx + 2):
            for gy in range(cy - 1, cy + 2):
                for wid, i in self._cells.get((gx, gy), ()):
                    if (wid, i) in seen:
                        continue
                    seen.add((wid, i))
                    way = self.ways[wid]
                    (x0, y0), (x1, y1) = way.pts[i], way.pts[i + 1]
                    dx, dy = x1 - x0, y1 - y0
                    seg2 = dx * dx + dy * dy
                    if seg2 < 1e-9:
                        continue
                    u = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / seg2))
                    d = math.hypot(x - (x0 + u * dx), y - (y0 + u * dy))
                    if d > radius:
                        continue
                    bearing = math.degrees(math.atan2(dx, dy)) % 360.0
                    if heading is None:
                        dh, fwd = 0.0, None
                    else:
                        hd = heading_diff(heading, bearing)
                        if way.oneway:
                            dh, fwd = hd, hd <= 90.0
                        else:
                            dh, fwd = min(hd, 180.0 - hd), hd <= 90.0
                    if wid not in best or d < best[wid][0]:
                        along = sum(math.dist(way.pts[k], way.pts[k + 1]) for k in range(i)) + u * math.sqrt(seg2)
                        best[wid] = (d, dh, along, fwd)
        return best

    def match(self, lat: float, lon: float, heading: Optional[float], state: MatchState, p: Params) -> Optional[MapMatch]:
        """Match a position (and heading, if reliable) to a way. Updates `state`. None = no way nearby."""
        x, y = latlon_to_local(self.lat0, self.lon0, lat, lon)
        cands = self._candidates(x, y, heading, p.map_radius)
        if not cands:
            state.way_id = None
            return None
        raw = {wid: (d / p.map_sigma_pos) ** 2 + (dh / p.map_sigma_head) ** 2 for wid, (d, dh, _, _) in cands.items()}
        scores = dict(raw)
        if state.way_id is not None:
            for wid in scores:
                if not self.adjacent(state.way_id, wid):
                    scores[wid] += p.map_jump_penalty      # continuity: prefer staying on a connected way
        best = min(scores, key=scores.get)
        level = self.ways[best].level
        # Confidence uses the raw (unpenalised) evidence: the continuity penalty must not make a wrong,
        # sticky match look certain.
        other = [r for w, r in raw.items() if self.ways[w].level != level]
        margin = (min(other) - raw[best]) if other else float("inf")
        d, _, along, fwd = cands[best]
        state.way_id = best
        return MapMatch(best, level, d, margin, along, fwd)

    def grade_separated(self, a: Optional[MapMatch], b: Optional[MapMatch], p: Params) -> bool:
        """True only when BOTH vehicles are confidently matched to ways on different levels that are not
        connected (a flyover and the road under it). Anything doubtful returns False (= use geometry)."""
        if a is None or b is None or a.level == b.level:
            return False
        if self.adjacent(a.way_id, b.way_id):
            return False
        return all(m.dist <= p.map_max_dist and m.margin >= p.map_min_margin for m in (a, b))
