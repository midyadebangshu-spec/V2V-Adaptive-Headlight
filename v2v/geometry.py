"""Geometry for the V2V dipper: local frame, extrapolation, time to crossing.

Conventions
-----------
* Local frame: x = east, y = north, metres, origin at the own vehicle.
* Heading: degrees clockwise from north (GPS course convention).
* Yaw rate: degrees per second, positive = turning clockwise (heading increases).
* Own frame: "longitudinal" is along own heading (positive = ahead),
  "lateral" is positive to the right of own heading.
"""

import math
from dataclasses import dataclass
from typing import Optional, Tuple

EARTH_R = 6371000.0


@dataclass(frozen=True)
class OwnState:
    """Own vehicle state as estimated by the module (already fused)."""
    timestamp: float
    lat: float
    lon: float
    speed: float            # m/s, vehicle (wheel) speed or GPS fallback
    heading: float          # degrees clockwise from north
    yaw_rate: float = 0.0   # deg/s


@dataclass(frozen=True)
class Relative:
    """Another vehicle as seen from the own vehicle at one instant."""
    range: float                  # straight-line distance, m
    closing_speed: float          # m/s, range rate, positive = getting closer (-> 0 at closest approach)
    rel_speed: float              # m/s, magnitude of relative velocity (steady through a pass)
    t_cross: Optional[float]      # s to closest approach; negative = already passed; None = no relative motion
    longitudinal: float           # m, positive = ahead of own vehicle
    lateral: float                # m, positive = to the right
    heading_diff: float           # degrees, 0..180 (instantaneous)
    t_cpa: Optional[float]        # s to PREDICTED closest approach along both vehicles' (curved) paths; None if not approaching
    cpa_dist: float               # m, predicted minimum separation (a curve-aware 'miss distance')
    cpa_heading_diff: float       # degrees, heading difference at that predicted closest approach


def latlon_to_local(lat0: float, lon0: float, lat: float, lon: float) -> Tuple[float, float]:
    """Equirectangular projection around (lat0, lon0); fine for a few km."""
    x = math.radians(lon - lon0) * math.cos(math.radians(lat0)) * EARTH_R
    y = math.radians(lat - lat0) * EARTH_R
    return x, y


def local_to_latlon(lat0: float, lon0: float, x: float, y: float) -> Tuple[float, float]:
    lat = lat0 + math.degrees(y / EARTH_R)
    lon = lon0 + math.degrees(x / (EARTH_R * math.cos(math.radians(lat0))))
    return lat, lon


def heading_diff(a: float, b: float) -> float:
    """Smallest absolute angle between two headings, 0..180 degrees."""
    d = abs((a - b) % 360.0)
    return min(d, 360.0 - d)


def velocity(speed: float, heading: float) -> Tuple[float, float]:
    h = math.radians(heading)
    return speed * math.sin(h), speed * math.cos(h)


def extrapolate(x: float, y: float, speed: float, heading: float,
                yaw_rate: float, dt: float) -> Tuple[float, float, float]:
    """Constant-speed, constant-yaw-rate prediction. Returns (x, y, heading)."""
    h0 = math.radians(heading)
    w = math.radians(yaw_rate)
    if abs(w) < 1e-6:
        return x + speed * dt * math.sin(h0), y + speed * dt * math.cos(h0), heading % 360.0
    h1 = h0 + w * dt
    nx = x + speed / w * (math.cos(h0) - math.cos(h1))
    ny = y + speed / w * (math.sin(h1) - math.sin(h0))
    return nx, ny, math.degrees(h1) % 360.0


def time_to_crossing(r: Tuple[float, float], v_rel: Tuple[float, float]) -> Optional[float]:
    """Time to closest approach, t = -(r . v) / |v|^2. None if no relative motion."""
    v2 = v_rel[0] ** 2 + v_rel[1] ** 2
    if v2 < 1e-9:
        return None
    return -(r[0] * v_rel[0] + r[1] * v_rel[1]) / v2


def predict_cpa(own: OwnState, ox: float, oy: float, o_speed: float, o_heading: float,
                o_yaw: float, closing: float, rng: float,
                step: float = 0.25, max_horizon: float = 20.0, min_horizon: float = 3.0):
    """Predicted closest approach if both vehicles keep speed and yaw rate.

    Stepping both vehicles along constant-turn-rate arcs lets two vehicles on a
    bend be recognised as oncoming even though their instantaneous lateral
    offset is large. Returns (t_cpa, cpa_dist, cpa_heading_diff); t_cpa is None
    when the vehicles are not approaching.
    """
    if closing <= 0.0:
        return None, rng, heading_diff(own.heading, o_heading)
    horizon = min(max_horizon, max(min_horizon, 2.0 * rng / closing))
    ax, ay, ah = 0.0, 0.0, own.heading
    bx, by, bh = ox, oy, o_heading
    best = (math.hypot(bx - ax, by - ay), 0.0, heading_diff(ah, bh))
    for i in range(1, int(horizon / step) + 1):
        ax, ay, ah = extrapolate(ax, ay, own.speed, ah, own.yaw_rate, step)
        bx, by, bh = extrapolate(bx, by, o_speed, bh, o_yaw, step)
        d = math.hypot(bx - ax, by - ay)
        if d < best[0]:
            best = (d, i * step, heading_diff(ah, bh))
    return best[1], best[0], best[2]


def compute_relative(own: OwnState, other, now: float) -> Relative:
    """Relative state of `other` (a Packet) at time `now`, seen from `own`.

    `other` is extrapolated from its packet timestamp to `now`, which also
    compensates for latency. `own` is taken as current at `now`.
    """
    ox, oy = latlon_to_local(own.lat, own.lon, other.lat, other.lon)
    dt = max(0.0, now - other.timestamp)
    ox, oy, o_heading = extrapolate(ox, oy, other.speed, other.heading, other.yaw_rate, dt)

    vo = velocity(other.speed, o_heading)
    vs = velocity(own.speed, own.heading)
    v_rel = (vo[0] - vs[0], vo[1] - vs[1])
    r = (ox, oy)

    rng = math.hypot(ox, oy)
    closing = -(ox * v_rel[0] + oy * v_rel[1]) / rng if rng > 1e-6 else 0.0

    t_cpa, cpa_dist, cpa_hd = predict_cpa(own, ox, oy, other.speed, o_heading,
                                          other.yaw_rate, closing, rng)

    h = math.radians(own.heading)
    fwd = (math.sin(h), math.cos(h))
    right = (math.cos(h), -math.sin(h))
    return Relative(
        range=rng,
        closing_speed=closing,
        rel_speed=math.hypot(*v_rel),
        t_cross=time_to_crossing(r, v_rel),
        longitudinal=ox * fwd[0] + oy * fwd[1],
        lateral=ox * right[0] + oy * right[1],
        heading_diff=heading_diff(own.heading, o_heading),
        t_cpa=t_cpa,
        cpa_dist=cpa_dist,
        cpa_heading_diff=cpa_hd,
    )
