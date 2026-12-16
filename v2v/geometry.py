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
from dataclasses import dataclass, field
from functools import cached_property
from typing import Optional, Tuple

import numpy as np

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
    baro_m: Optional[float] = None   # barometric height, m (own sensor; per-unit offset not removed), None = no barometer


@dataclass(frozen=True)
class Relative:
    """Another vehicle as seen from the own vehicle at one instant.

    The curve-aware prediction (t_cpa, cpa_dist, cpa_heading_diff) is computed
    lazily, on first access: most tracks (behind us, same direction, moving
    apart) are rejected by cheap tests before the prediction is ever needed.
    """
    range: float                  # straight-line distance, m
    closing_speed: float          # m/s, range rate, positive = getting closer (-> 0 at closest approach)
    rel_speed: float              # m/s, magnitude of relative velocity (steady through a pass)
    t_cross: Optional[float]      # s to closest approach, straight-line; negative = already passed; None = no relative motion
    longitudinal: float           # m, positive = ahead of own vehicle
    lateral: float                # m, positive = to the right
    heading_diff: float           # degrees, 0..180 (instantaneous)
    _ctx: Optional[tuple] = field(default=None, repr=False, compare=False)

    @cached_property
    def _pred(self):
        if self._ctx is None:
            return None, self.range, self.heading_diff
        own, ox, oy, o_speed, o_heading, o_yaw = self._ctx
        return predict_cpa(own, ox, oy, o_speed, o_heading, o_yaw, self.closing_speed, self.range)

    @property
    def t_cpa(self) -> Optional[float]:
        """s to PREDICTED closest approach along both (curved) paths; None if not approaching."""
        return self._pred[0]

    @property
    def cpa_dist(self) -> float:
        """m, predicted minimum separation (a curve-aware 'miss distance')."""
        return self._pred[1]

    @property
    def cpa_heading_diff(self) -> float:
        """degrees, heading difference at that predicted closest approach."""
        return self._pred[2]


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


def _arc_positions(x0: float, y0: float, speed: float, heading: float, yaw_rate: float, tau):
    """Vectorised constant-speed, constant-yaw-rate positions and headings at times `tau`
    (numpy array). Closed form of `extrapolate`; headings in radians."""
    h0 = math.radians(heading)
    w = math.radians(yaw_rate)
    if abs(w) < 1e-6:
        return x0 + speed * tau * math.sin(h0), y0 + speed * tau * math.cos(h0), h0 + 0.0 * tau
    h1 = h0 + w * tau
    return (x0 + speed / w * (math.cos(h0) - np.cos(h1)),
            y0 + speed / w * (np.sin(h1) - math.sin(h0)), h1)


def predict_cpa(own: OwnState, ox: float, oy: float, o_speed: float, o_heading: float,
                o_yaw: float, closing: float, rng: float,
                step: float = 0.25, max_horizon: float = 20.0, min_horizon: float = 3.0):
    """Predicted closest approach if both vehicles keep speed and yaw rate.

    Both vehicles are advanced along constant-turn-rate arcs, so two vehicles on
    a bend are recognised as oncoming even though their instantaneous lateral
    offset is large. Returns (t_cpa, cpa_dist, cpa_heading_diff); t_cpa is None
    when the vehicles are not approaching.
    """
    if closing <= 0.0:
        return None, rng, heading_diff(own.heading, o_heading)
    horizon = min(max_horizon, max(min_horizon, 2.0 * rng / closing))
    tau = np.arange(0, int(horizon / step) + 1) * step
    ax, ay, ah = _arc_positions(0.0, 0.0, own.speed, own.heading, own.yaw_rate, tau)
    bx, by, bh = _arc_positions(ox, oy, o_speed, o_heading, o_yaw, tau)
    d = np.hypot(bx - ax, by - ay)
    k = int(np.argmin(d))                      # first minimum, as the stepped version
    dh = abs(math.degrees(float(bh[k] - ah[k])) % 360.0)
    return float(tau[k]), float(d[k]), min(dh, 360.0 - dh)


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
        _ctx=(own, ox, oy, other.speed, o_heading, other.yaw_rate),
    )
