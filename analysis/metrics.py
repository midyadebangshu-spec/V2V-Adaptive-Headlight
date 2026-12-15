"""Metrics from a simulation Trace (spec section 13), using SIMULATOR TRUTH.

The glare model here is a GEOMETRIC PROXY with placeholder numbers [P]: a high
beam "glares" a driver who is inside its cone and within glare range, and who
is facing it. It is not photometric; replace with a cited intensity pattern
and glare threshold before presenting results (open item in the spec).
"""

import math
from collections import defaultdict
from dataclasses import dataclass
from typing import Dict, List, Optional

from v2v.geometry import heading_diff


@dataclass(frozen=True)
class MetricsConfig:
    beam_half_angle_deg: float = 10.0   # [P] high-beam cone half-angle
    glare_range_m: float = 400.0        # [P] beyond this a high beam is not counted as glare
    encounter_max_range_m: float = 30.0  # closest approach below this counts as an encounter
    required_dip_range_m: float = 100.0  # [P] both vehicles should be dipped by this range


def _bearing(dx: float, dy: float) -> float:
    return math.degrees(math.atan2(dx, dy)) % 360.0     # clockwise from north


def _by_time(trace):
    by = defaultdict(dict)
    for r in trace.rows:
        by[r.t][r.vid] = r
    return dict(sorted(by.items()))


def glare_seconds(trace, mc: MetricsConfig = MetricsConfig()) -> Dict[str, float]:
    """Seconds each victim spends facing another vehicle's high beam inside its cone."""
    dt = trace.cfg.step_s
    per_victim: Dict[str, float] = defaultdict(float)
    for t, rows in _by_time(trace).items():
        for s in rows.values():
            if not s.beam_high:
                continue
            for v in rows.values():
                if v.vid == s.vid:
                    continue
                dx, dy = v.x - s.x, v.y - s.y
                d = math.hypot(dx, dy)
                if d > mc.glare_range_m or d < 1e-6:
                    continue
                if heading_diff(s.heading, _bearing(dx, dy)) > mc.beam_half_angle_deg:
                    continue                                   # victim outside the beam cone
                if heading_diff(v.heading, _bearing(-dx, -dy)) > 90.0:
                    continue                                   # victim is not facing the source
                per_victim[v.vid] += dt
    return dict(per_victim)


def encounters(trace, mc: MetricsConfig = MetricsConfig()) -> List[dict]:
    """One entry per vehicle pair that comes within encounter_max_range_m, with per-vehicle detail."""
    by = _by_time(trace)
    dt = trace.cfg.step_s
    pairs = defaultdict(list)                                   # (a,b) -> [(t, range)]
    for t, rows in by.items():
        ids = sorted(rows)
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                pairs[(a, b)].append((t, math.hypot(rows[a].x - rows[b].x, rows[a].y - rows[b].y)))
    out = []
    for (a, b), series in pairs.items():
        t_c, r_min = min(series, key=lambda s: s[1])
        if r_min > mc.encounter_max_range_m:
            continue
        rng_at = dict(series)
        enc = {"pair": (a, b), "t_cross": t_c, "min_range": r_min, "vehicles": {}}
        for vid in (a, b):
            rows = [(t, by[t][vid]) for t in rng_at if vid in by[t]]
            equipped = rows[0][1].equipped
            before = [(t, r) for t, r in rows if t <= t_c]
            after = [(t, r) for t, r in rows if t > t_c]
            dipped_before = [(t, r) for t, r in before if not r.beam_high]
            d = {"equipped": equipped}
            # distance at which this vehicle went to low beam for good before the crossing
            run_start = None
            for t, r in reversed(before):
                if r.beam_high:
                    break
                run_start = t
            d["dip_range"] = rng_at[run_start] if run_start is not None else None
            # release: first step after the crossing with high beam again
            rel = next((t for t, r in after if r.beam_high), None)
            d["release_lag_s"] = (rel - t_c) if (rel is not None and run_start is not None) else None
            # high beam between first dip and the crossing = early release (harmful)
            if run_start is not None:
                d["early_release"] = any(r.beam_high for t, r in before if t >= run_start)
            else:
                d["early_release"] = False
            d["veto_before_s"] = sum(dt for t, r in before if r.state == "dipped")
            d["veto_after_s"] = sum(dt for t, r in after if r.state == "dipped")
            d["low_beam_s"] = sum(dt for t, r in rows if not r.beam_high)
            d["flicker"] = sum(1 for (_, p), (_, q) in zip(rows, rows[1:]) if p.beam_high != q.beam_high)
            enc["vehicles"][vid] = d
        # correct dip: both on low beam when the true range first falls to the required range
        t_req = next((t for t, r in series if t <= t_c and r <= mc.required_dip_range_m), None)
        enc["correct_dip"] = (t_req is not None and all(not by[t_req][v].beam_high for v in (a, b)))
        out.append(enc)
    return out


GLARE_RANGES_M = (100.0, 150.0, 200.0, 300.0, 400.0)


def summarize(trace, mc: MetricsConfig = MetricsConfig()) -> dict:
    glare = glare_seconds(trace, mc)
    # The headline glare number depends directly on the placeholder glare range,
    # so always report it across a sweep of ranges. The system removes glare inside
    # its dip range; whether that is "enough" needs a cited glare threshold.
    glare_by_range = {r: sum(glare_seconds(trace, MetricsConfig(
        mc.beam_half_angle_deg, r, mc.encounter_max_range_m, mc.required_dip_range_m)).values())
        for r in GLARE_RANGES_M}
    encs = encounters(trace, mc)
    vs = [d for e in encs for d in e["vehicles"].values()]
    dips = [d["dip_range"] for d in vs if d["dip_range"] is not None]
    lags = [d["release_lag_s"] for d in vs if d["release_lag_s"] is not None]
    return {
        "glare_exposure_s": sum(glare.values()),
        "glare_by_victim_s": glare,
        "glare_by_range_s": glare_by_range,
        "encounters": len(encs),
        "correct_dip_rate": (sum(e["correct_dip"] for e in encs) / len(encs)) if encs else None,
        "mean_dip_range_m": (sum(dips) / len(dips)) if dips else None,
        "mean_release_lag_s": (sum(lags) / len(lags)) if lags else None,
        "early_releases": sum(d["early_release"] for d in vs),
        "flicker_total": sum(d["flicker"] for d in vs),
        "veto_before_crossing_s": sum(d["veto_before_s"] for d in vs),
        "veto_after_crossing_s": sum(d["veto_after_s"] for d in vs),
        "packets_sent": trace.stats.get("packets_sent"),
        "packets_delivered": trace.stats.get("packets_delivered"),
        "detail": encs,
    }
