"""Oncoming test, dip trigger and release allowance (spec sections 8.3, 8.5, 10).

Pure functions of a `Relative` and `Params`; no state, no SUMO.

Map-based checks (same way / opposite direction, path distance) are not here
yet: this is the geometric fallback trigger from spec section 7.
"""

from .geometry import Relative
from .params import Params


def dip_range(v_close: float, p: Params) -> float:
    """D_dip = max(D_min, v_close * T_dip), capped by radio range."""
    return min(p.radio_range, max(p.d_min, v_close * p.t_dip))


def allowance(v_close: float, p: Params) -> float:
    """Time after crossing before high beam may return.

    allowance = max(floor, gap_needed / v_rel). Used by the lost-packet FALLBACK
    only. Covers uncertainty about the crossing instant, side spill during the
    pass and re-dip flicker. (It is NOT about mirror glare: after an oncoming
    pass the beams point away from each other.) v_rel is floored at
    v_close_min so slow approaches stay bounded.
    """
    return max(p.allowance_floor, p.gap_needed / max(v_close, p.v_close_min))


def is_oncoming(rel: Relative, p: Params) -> bool:
    """Oncoming = ahead, approaching, and on course to pass close (predicted miss
    distance <= lat_max) while heading in opposite directions at that moment
    (cpa_heading_diff). Using the PREDICTED closest approach, not the
    instantaneous lateral offset and heading difference, is what lets two
    vehicles on a bend be recognised (spec 7, 8.3)."""
    if rel.longitudinal <= 0.0:                         # ahead, not behind
        return False
    if rel.closing_speed >= p.v_close_min:              # approaching, not parallel/stationary
        return (rel.cpa_dist <= p.lat_max               # will pass close, not on a parallel road
                and rel.cpa_heading_diff >= 180.0 - p.theta_onc)   # opposite directions at the pass
    return is_facing_slow(rel, p)


def is_facing_slow(rel: Relative, p: Params) -> bool:
    """Standoff: a vehicle ahead that is facing us, in our lane corridor and close, while the
    closing speed is about zero (one or both stopped). It still blinds us, so it counts as oncoming.
    Only inside d_min: a far stationary car ahead is not worth a dip."""
    return (rel.longitudinal > 0.0
            and -p.opening_eps <= rel.closing_speed < p.v_close_min
            and abs(rel.lateral) <= p.lat_max
            and rel.heading_diff >= 180.0 - p.theta_onc
            and rel.range <= p.d_min)


def in_dip_range(rel: Relative, p: Params) -> bool:
    t = rel.t_cpa if rel.t_cpa is not None else rel.t_cross
    by_time = t is not None and 0.0 <= t <= p.t_dip
    by_range = rel.range <= dip_range(rel.closing_speed, p)
    return by_time or by_range


def trigger_condition(rel: Relative, p: Params) -> bool:
    """True when this single observation says 'dip'. Confirmation over
    n_confirm consecutive packets is the caller's job."""
    return is_oncoming(rel, p) and in_dip_range(rel, p)
