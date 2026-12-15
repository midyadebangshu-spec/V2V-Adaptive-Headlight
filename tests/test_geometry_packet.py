import math

import pytest

from v2v import geometry as g
from v2v.packet import Packet, PseudonymRotator
from v2v.params import Params
from tests.helpers import LAT0, LON0, own_state, packet


def test_latlon_roundtrip():
    x, y = g.latlon_to_local(LAT0, LON0, *g.local_to_latlon(LAT0, LON0, 123.4, -567.8))
    assert x == pytest.approx(123.4, abs=1e-6)
    assert y == pytest.approx(-567.8, abs=1e-6)


def test_heading_diff_wraps():
    assert g.heading_diff(350, 10) == pytest.approx(20)
    assert g.heading_diff(0, 180) == pytest.approx(180)
    assert g.heading_diff(90, 90) == 0


def test_extrapolate_straight():
    x, y, h = g.extrapolate(0, 0, 10, 90, 0, 2)   # east at 10 m/s for 2 s
    assert (x, y, h) == pytest.approx((20, 0, 90))


def test_extrapolate_quarter_turn_arc():
    # radius = v / w. 10 m/s at 9 deg/s: 10 s sweeps 90 degrees, clockwise from north.
    w = 9.0
    x, y, h = g.extrapolate(0, 0, 10, 0, w, 10)
    r = 10 / math.radians(w)
    assert h == pytest.approx(90)
    assert x == pytest.approx(r, rel=1e-6)
    assert y == pytest.approx(r, rel=1e-6)


def test_time_to_crossing_head_on():
    # Other 400 m ahead, closing at 40 m/s: crossing in 10 s.
    t = g.time_to_crossing((0, 400), (0, -40))
    assert t == pytest.approx(10)


def test_time_to_crossing_negative_after_pass_and_none_if_static():
    assert g.time_to_crossing((0, -40), (0, -40)) == pytest.approx(-1.0)
    assert g.time_to_crossing((0, 100), (0, 0)) is None


def test_relative_head_on():
    own = own_state(0, 0, 0, 20, 0)
    pkt = packet("o", 0, 3.5, 400, 20, 180)
    rel = g.compute_relative(own, pkt, 0)
    assert rel.range == pytest.approx(math.hypot(3.5, 400), rel=1e-6)
    assert rel.closing_speed == pytest.approx(40, rel=1e-3)
    assert rel.t_cross == pytest.approx(10, rel=1e-3)
    assert rel.longitudinal == pytest.approx(400, abs=1e-3)
    assert rel.lateral == pytest.approx(3.5, abs=1e-3)   # to the right
    assert rel.heading_diff == pytest.approx(180)


def test_relative_compensates_latency():
    # Packet sent at t=0 from y=400, now t=1: other has moved 20 m closer.
    own = own_state(1, 0, 20, 20, 0)
    pkt = packet("o", 0, 0, 400, 20, 180)
    rel = g.compute_relative(own, pkt, 1.0)
    assert rel.longitudinal == pytest.approx(400 - 20 - 20, abs=1e-3)


def test_relative_same_direction_is_not_closing_fast():
    own = own_state(0, 0, 0, 20, 0)
    rel = g.compute_relative(own, packet("o", 0, 0, 50, 20, 0), 0)
    assert rel.closing_speed == pytest.approx(0, abs=1e-6)
    assert rel.heading_diff == pytest.approx(0)


def test_relative_passed_has_negative_t_cross():
    own = own_state(0, 0, 0, 20, 0)
    rel = g.compute_relative(own, packet("o", 0, 3.5, -40, 20, 180), 0)
    assert rel.t_cross < 0 and rel.closing_speed < 0 and rel.longitudinal < 0


def test_packet_roundtrip_and_validation():
    p = packet("abc", 12.5, 10, 20, 15, 90)
    assert Packet.from_bytes(p.to_bytes()) == p
    with pytest.raises(ValueError):
        Packet("a", 0, 0, 0, 1, 0, speed_source="bogus")
    with pytest.raises(ValueError):
        Packet("a", 0, 99.0, 0, 1, 0)
    with pytest.raises(ValueError):
        Packet("a", 0, 0, 0, -1, 0)


def test_pseudonym_rotation_is_seeded_and_rotates():
    a, b = PseudonymRotator(1, 10), PseudonymRotator(1, 10)
    assert a.id_at(0) == b.id_at(0)
    first = a.id_at(0)
    assert a.id_at(5) == first
    assert a.id_at(10) != first


def test_params_validation():
    with pytest.raises(ValueError):
        Params(d_min=200, d_restore=100)
