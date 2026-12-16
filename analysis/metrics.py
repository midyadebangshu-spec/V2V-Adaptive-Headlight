"""Metrics from a simulation Trace (spec section 13), vectorised for many vehicles.

Two kinds of evidence are joined here:
* SIMULATOR TRUTH (positions, headings, true beam state) for glare and ranges;
* the module's own DECISION LOG (dip and release events) for what it decided.

The glare model is a GEOMETRIC PROXY with placeholder numbers [P]: a high beam
"glares" a driver who is inside its cone, within glare range, and facing it.
It is not photometric. Replace with a cited intensity pattern and glare
threshold before presenting results (open item in the spec). Because the
headline depends directly on the assumed glare range, glare is always also
reported across a sweep of ranges.
"""

from collections import defaultdict
from dataclasses import dataclass
from typing import Dict, List

import numpy as np


@dataclass(frozen=True)
class MetricsConfig:
    beam_half_angle_deg: float = 10.0    # [P] high-beam cone half-angle
    glare_range_m: float = 400.0         # [P] beyond this a high beam is not counted as glare
    encounter_max_range_m: float = 30.0  # closest approach below this counts as an encounter
    required_dip_range_m: float = 100.0  # [P] both vehicles should be dipped by this range
    oncoming_min_heading_deg: float = 150.0   # pair counts as oncoming above this heading difference
    early_release_tol_s: float = 0.2     # release this long before the crossing is not "early"
    level_separated_m: float = 3.0       # [P] TRUE height difference at or above which two vehicles cannot see each other (flyover over road): no glare, not an encounter


GLARE_RANGES_M = (100.0, 150.0, 200.0, 300.0, 400.0)


class _Arrays:
    """Trace rows as (time x vehicle) arrays; absent = NaN / False."""

    def __init__(self, trace):
        rows = trace.rows
        self.vids = sorted({r.vid for r in rows})
        self.times = sorted({r.t for r in rows})
        vi = {v: i for i, v in enumerate(self.vids)}
        ti = {t: k for k, t in enumerate(self.times)}
        T, N = len(self.times), len(self.vids)
        self.X = np.full((T, N), np.nan)
        self.Y = np.full((T, N), np.nan)
        self.H = np.full((T, N), np.nan)
        self.Z = np.zeros((T, N))
        self.beam = np.zeros((T, N), bool)
        self.present = np.zeros((T, N), bool)
        self.dipped = np.zeros((T, N), bool)
        self.suspended = np.zeros((T, N), bool)
        self.equipped = np.zeros(N, bool)
        for r in rows:
            k, i = ti[r.t], vi[r.vid]
            self.X[k, i], self.Y[k, i], self.H[k, i] = r.x, r.y, r.heading
            self.Z[k, i] = getattr(r, "z", 0.0)
            self.beam[k, i] = r.beam_high
            self.present[k, i] = True
            self.dipped[k, i] = r.state == "dipped"
            self.suspended[k, i] = r.state == "suspended"
            self.equipped[i] = r.equipped
        self.T, self.N, self.dt = T, N, trace.cfg.step_s
        self.vi = vi


def _hd(a, b):
    d = np.abs((a - b) % 360.0)
    return np.minimum(d, 360.0 - d)


def _bearing(dx, dy):
    return np.degrees(np.arctan2(dx, dy)) % 360.0


def _scan(A: _Arrays, mc: MetricsConfig, ranges):
    """One pass over time (in chunks) computing: victim glare seconds per glare
    range, unjustified-veto seconds, and each pair's closest approach."""
    N = A.N
    glare = {r: np.zeros(N) for r in ranges}
    unjustified = np.zeros(N)
    from_susp = np.zeros(N)      # victim-seconds of glare (at mc.glare_range_m) from a driver-overridden source
    dmin = np.full((N, N), np.inf)
    tmin = np.zeros((N, N), int)
    maxr = max(ranges)
    with np.errstate(invalid="ignore"):
        for k0 in range(0, A.T, 250):
            sl = slice(k0, min(A.T, k0 + 250))
            X, Y, H, B = A.X[sl], A.Y[sl], A.H[sl], A.beam[sl]
            Z = A.Z[sl]
            sep = np.abs(Z[:, None, :] - Z[:, :, None]) >= mc.level_separated_m    # different levels: no line of sight
            dx = X[:, None, :] - X[:, :, None]          # [t, s, v] = pos_v - pos_s
            dy = Y[:, None, :] - Y[:, :, None]
            dist = np.hypot(dx, dy)
            bear = _bearing(dx, dy)                      # bearing s -> v
            # --- glare: source s high, victim v in s's cone, facing s
            cone = _hd(H[:, :, None], bear) <= mc.beam_half_angle_deg
            facing = _hd(H[:, None, :], (bear + 180.0) % 360.0) <= 90.0
            ok = cone & facing & B[:, :, None] & (dist > 1e-6) & (dist <= maxr) & ~sep
            for r in ranges:
                glare[r] += (ok & (dist <= r)).any(axis=1).sum(axis=0) * A.dt
            okm = ok & (dist <= mc.glare_range_m) & A.suspended[sl][:, :, None]
            from_susp += okm.any(axis=1).sum(axis=0) * A.dt
            # --- veto justified? viewer i has an oncoming vehicle j ahead within glare range
            fx, fy = np.sin(np.radians(H)), np.cos(np.radians(H))      # [t, i]
            lon = dx * fx[:, :, None] + dy * fy[:, :, None]            # j relative to i, along i's heading
            lat = dx * fy[:, :, None] - dy * fx[:, :, None]
            opp = _hd(H[:, :, None], H[:, None, :]) >= mc.oncoming_min_heading_deg
            just = (opp & (lon > 0) & (np.abs(lat) <= 20.0) & (dist <= mc.glare_range_m) & ~sep).any(axis=2)
            unjustified += (A.dipped[sl] & ~just).sum(axis=0) * A.dt
            # --- closest approach per pair
            d = np.where(np.isnan(dist), np.inf, dist)
            cm = d.min(axis=0)
            better = cm < dmin
            dmin = np.where(better, cm, dmin)
            tmin = np.where(better, k0 + d.argmin(axis=0), tmin)
    return glare, unjustified, dmin, tmin, from_susp


def glare_seconds(trace, mc: MetricsConfig = MetricsConfig()) -> Dict[str, float]:
    """Seconds each victim spends facing at least one other vehicle's high beam inside its cone."""
    A = _Arrays(trace)
    if A.N == 0:
        return {}
    glare = _scan(A, mc, (mc.glare_range_m,))[0]
    g = glare[mc.glare_range_m]
    return {v: float(g[i]) for i, v in enumerate(A.vids) if g[i] > 0}


def _events_by_partner(trace):
    """vehicle -> partner (true id) -> chronological [(t, kind, detail)] for dip/release events."""
    out = defaultdict(lambda: defaultdict(list))
    for vid, evs in trace.events.items():
        for e in evs:
            if e.kind in ("dip", "track_clear", "release") and e.vehicle_id in trace.pseudonyms:
                out[vid][trace.pseudonyms[e.vehicle_id]].append((e.t, e.kind, e.detail))
    return out


def encounters(trace, mc: MetricsConfig = MetricsConfig(), _A=None, _scan_out=None) -> List[dict]:
    """One entry per OPPOSITE-DIRECTION pair that comes within encounter_max_range_m.

    Per vehicle (from the decision log joined to truth): when it dipped for the
    partner and the true range then, whether that was early enough, when it
    released and how, and whether that release was EARLY (before the crossing).
    """
    A = _A or _Arrays(trace)
    if A.N == 0:
        return []
    dmin, tmin = (_scan_out or _scan(A, mc, (mc.glare_range_m,)))[2:4]
    ev = _events_by_partner(trace)
    out = []
    for i in range(A.N):
        for j in range(i + 1, A.N):
            if dmin[i, j] > mc.encounter_max_range_m:
                continue
            k = tmin[i, j]
            if _hd(A.H[k, i], A.H[k, j]) < mc.oncoming_min_heading_deg:
                continue                                     # same-direction pass or follow, not oncoming
            if abs(A.Z[k, i] - A.Z[k, j]) >= mc.level_separated_m:
                continue                                     # one is on a flyover over the other: they cannot dazzle each other
            t_c = A.times[k]
            rng = np.hypot(A.X[:, i] - A.X[:, j], A.Y[:, i] - A.Y[:, j])
            enc = {"pair": (A.vids[i], A.vids[j]), "t_cross": t_c, "min_range": float(dmin[i, j]), "vehicles": {}}
            for a, b, ia, ib in ((A.vids[i], A.vids[j], i, j), (A.vids[j], A.vids[i], j, i)):
                d = {"equipped": bool(A.equipped[ia]), "dip_t": None, "dip_range": None, "release_t": None,
                     "release_lag_s": None, "release_how": None, "early_release": False, "dipped_in_time": False}
                evs = ev.get(a, {}).get(b, [])
                dips = [e for e in evs if e[1] == "dip" and e[0] <= t_c]
                if dips:
                    t_dip = dips[-1][0]                       # the dip that holds at the crossing
                    d["dip_t"] = t_dip
                    d["dip_range"] = float(rng[A.times.index(t_dip)])
                    d["dipped_in_time"] = d["dip_range"] >= mc.required_dip_range_m
                    # When this partner stopped needing the veto (per-track), not when the whole
                    # beam was released (which also waits for every other tracked vehicle).
                    clears = [e for e in evs if e[1] == "track_clear" and e[0] >= t_dip]
                    if clears:
                        d["release_t"], d["release_how"] = clears[0][0], clears[0][2].get("how")
                        d["release_lag_s"] = d["release_t"] - t_c
                    # EARLY RELEASE = the beam was actually released (all tracks clear) while this
                    # partner was still approaching, i.e. before the crossing.
                    rels = [e for e in evs if e[1] == "release" and e[0] >= t_dip]
                    d["early_release"] = bool(rels) and rels[0][0] < t_c - mc.early_release_tol_s
                enc["vehicles"][a] = d
            nb = sum(d["equipped"] for d in enc["vehicles"].values())
            enc["equipment"] = {2: "both", 1: "one", 0: "none"}[nb]
            enc["correct_dip"] = all(d["dipped_in_time"] for d in enc["vehicles"].values())
            out.append(enc)
    return out


def summarize(trace, mc: MetricsConfig = MetricsConfig()) -> dict:
    A = _Arrays(trace)
    if A.N == 0:
        return {"glare_exposure_s": 0.0, "encounters": 0}
    scan = _scan(A, mc, GLARE_RANGES_M if mc.glare_range_m in GLARE_RANGES_M
                                           else GLARE_RANGES_M + (mc.glare_range_m,))
    glare, unjustified, dmin, tmin, from_susp = scan
    encs = encounters(trace, mc, A, scan)
    vs = [d for e in encs for d in e["vehicles"].values()]
    dips = [d["dip_range"] for d in vs if d["dip_range"] is not None]
    lags = [d["release_lag_s"] for d in vs if d["release_lag_s"] is not None]
    by_eq = {}
    for kind in ("both", "one", "none"):
        es = [e for e in encs if e["equipment"] == kind]
        by_eq[kind] = {"encounters": len(es),
                       "correct_dip_rate": (sum(e["correct_dip"] for e in es) / len(es)) if es else None}
    g = glare[mc.glare_range_m]
    eq = A.equipped
    flicker = int(((A.beam[1:] != A.beam[:-1]) & A.present[1:] & A.present[:-1])[:, eq].sum()) if eq.any() else 0
    veto_s = float(A.dipped.sum(axis=0)[eq].sum() * A.dt) if eq.any() else 0.0
    unj_s = float(unjustified[eq].sum()) if eq.any() else 0.0
    return {
        "glare_exposure_s": float(g.sum()),
        "glare_by_victim_s": {v: float(g[i]) for i, v in enumerate(A.vids) if g[i] > 0},
        "glare_by_range_s": {r: float(glare[r].sum()) for r in GLARE_RANGES_M},
        "vehicles": A.N,
        "equipped_share": float(eq.mean()),
        "encounters": len(encs),
        "encounters_by_equipment": by_eq,
        "correct_dip_rate": (sum(e["correct_dip"] for e in encs) / len(encs)) if encs else None,
        "mean_dip_range_m": (sum(dips) / len(dips)) if dips else None,
        "mean_release_lag_s": (sum(lags) / len(lags)) if lags else None,
        "early_releases": sum(d["early_release"] for d in vs),
        "flicker_total": flicker,
        "veto_total_s": veto_s,
        "veto_unjustified_s": unj_s,
        "glare_from_overridden_s": float(from_susp.sum()),
        "overrides": sum(1 for evs in trace.events.values() for e in evs if e.kind == "override"),
        "overall_dips": sum(1 for evs in trace.events.values() for e in evs if e.kind == "dip"),
        "packets_sent": trace.stats.get("packets_sent"),
        "packets_delivered": trace.stats.get("packets_delivered"),
        "detail": encs,
    }
