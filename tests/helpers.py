"""Tiny kinematic harness for tests: two vehicles on a straight road, no SUMO."""

from dataclasses import dataclass
from typing import Callable, List, Optional

from v2v.beam_fsm import BeamController, Decision, Inputs
from v2v.geometry import OwnState, local_to_latlon
from v2v.packet import Packet
from v2v.params import Params

LAT0, LON0 = 13.0, 80.0


def own_state(t, x, y, speed, heading, yaw=0.0) -> OwnState:
    lat, lon = local_to_latlon(LAT0, LON0, x, y)
    return OwnState(t, lat, lon, speed, heading, yaw)


def packet(vid, t, x, y, speed, heading, beam_high=True, yaw=0.0) -> Packet:
    lat, lon = local_to_latlon(LAT0, LON0, x, y)
    return Packet(vid, t, lat, lon, speed, heading, yaw, beam_high)


@dataclass
class Sample:
    t: float
    decision: Decision
    range: float


def run_head_on(
    params: Optional[Params] = None,
    own_speed=20.0, other_speed=20.0, start_gap=800.0, lateral=3.5,
    duration=40.0, dt=0.1,
    deliver: Callable[[float], bool] = lambda t: True,
    inputs: Callable[[float], Inputs] = lambda t: Inputs(request_high=True),
    other_speed_fn: Optional[Callable[[float], float]] = None,
    controller: Optional[BeamController] = None,
) -> List[Sample]:
    """Own vehicle drives north from y=-start_gap/2; other drives south from
    y=+start_gap/2, offset laterally. Packets arrive instantly when deliver(t)."""
    ctl = controller or BeamController(params or Params(), own_id="own")
    out: List[Sample] = []
    ya, yb = -start_gap / 2, start_gap / 2
    n = int(round(duration / dt))
    for i in range(n + 1):
        t = round(i * dt, 6)
        vb = other_speed_fn(t) if other_speed_fn else other_speed
        own = own_state(t, 0.0, ya, own_speed, 0.0)
        if deliver(t):
            ctl.on_packet(packet("other", t, lateral, yb, vb, 180.0), own, t)
        d = ctl.step(t, own, inputs(t))
        out.append(Sample(t, d, abs(yb - ya)))
        ya += own_speed * dt
        yb -= vb * dt
    return out


def first_time(samples, pred):
    for s in samples:
        if pred(s):
            return s.t
    return None


def run_curve(R, v=20.0, params=None, gap_arc=700.0, dt=0.1, duration=40.0):
    """Two vehicles on one circular road of radius R, driving toward each other.
    Returns (samples, crossing_time). Heading is degrees clockwise from north."""
    import math
    ctl = BeamController(params or Params(), own_id="own")
    w = math.degrees(v / R)
    phi_a, phi_b = -gap_arc / R / 2, gap_arc / R / 2
    out, cross = [], None
    for i in range(int(duration / dt) + 1):
        t = round(i * dt, 6)
        xa, ya = R * (1 - math.cos(phi_a)), R * math.sin(phi_a)
        xb, yb = R * (1 - math.cos(phi_b)), R * math.sin(phi_b)
        own = own_state(t, xa, ya, v, math.degrees(phi_a) % 360, w)
        ctl.on_packet(packet("other", t, xb, yb, v, (math.degrees(phi_b) + 180) % 360, True, -w), own, t)
        out.append(Sample(t, ctl.step(t, own, Inputs(True)), math.hypot(xb - xa, yb - ya)))
        if cross is None and phi_a >= phi_b:
            cross = t
        phi_a += v / R * dt
        phi_b -= v / R * dt
    return out, cross
