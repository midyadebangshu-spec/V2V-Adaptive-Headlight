"""Regression tests for the gaps found in review: gates, curves, stuck dip,
packet validation, override edge, ID rotation."""

import pytest

from v2v.beam_fsm import BeamController, Inputs, State
from v2v.params import Params
from tests.helpers import first_time, own_state, packet, run_curve, run_head_on

P = Params()


def dipped(s):
    return s.decision.state == State.DIPPED


# ------------------------------------------------------------ 1. gates
def _run_with_own_speed(spd_fn, dur=30.0):
    ctl = BeamController(P, own_id="own")
    ya, yb, out = -400.0, 400.0, []
    for i in range(int(dur / 0.1) + 1):
        t = round(i * 0.1, 6)
        v = spd_fn(t)
        own = own_state(t, 0, ya, v, 0)
        ctl.on_packet(packet("o", t, 3.5, yb, 20, 180), own, t)
        out.append((t, v, ctl.step(t, own, Inputs(True))))
        ya += v * 0.1
        yb -= 2.0
    return out


def test_speed_drop_below_gate_mid_encounter_keeps_the_veto():
    out = _run_with_own_speed(lambda t: 20.0 if t < 16 else max(5.0, 20 - 4 * (t - 16)))
    slow = [(t, d) for t, v, d in out if v < P.v_min and 16 < t < 19]
    assert slow, "scenario must actually go below the speed gate"
    assert all(d.state == State.DIPPED and not d.output_high for t, d in slow)


def test_noisy_ambient_light_does_not_flicker_or_lift_the_veto():
    import random
    rnd = random.Random(1)
    s = run_head_on(inputs=lambda t: Inputs(True, ambient_lux=45 + rnd.uniform(-15, 15)))
    changes = sum(1 for a, b in zip(s, s[1:]) if a.decision.state != b.decision.state)
    assert changes <= 3
    assert not any(x.decision.output_high for x in s if 15.5 <= x.t <= 20.0)


def test_lit_patch_of_road_during_encounter_does_not_lift_the_veto():
    s = run_head_on(inputs=lambda t: Inputs(True, ambient_lux=1e4 if 17 <= t < 19 else 0))
    assert all(dipped(x) and not x.decision.output_high for x in s if 17 <= x.t < 19)


def test_hysteresis_holds_state_between_thresholds():
    ctl = BeamController(P)
    own = own_state(0, 0, 0, 20, 0)
    assert ctl.step(0, own, Inputs(True, ambient_lux=1000)).state == State.GATED_OFF
    # 40..60 lux is inside the hysteresis band (threshold 50, +/-20%): still gated
    assert ctl.step(1, own, Inputs(True, ambient_lux=45)).state == State.GATED_OFF
    assert ctl.step(2, own, Inputs(True, ambient_lux=30)).state == State.HIGH_ALLOWED
    assert ctl.step(3, own, Inputs(True, ambient_lux=55)).state == State.HIGH_ALLOWED
    assert ctl.step(4, own, Inputs(True, ambient_lux=70)).state == State.GATED_OFF


def test_low_speed_gate_hysteresis():
    ctl = BeamController(P)
    assert ctl.step(0, own_state(0, 0, 0, 10, 0), Inputs(True)).state == State.GATED_OFF
    assert ctl.step(1, own_state(1, 0, 0, 12, 0), Inputs(True)).state == State.GATED_OFF  # < v_min + v_hyst
    assert ctl.step(2, own_state(2, 0, 0, 14, 0), Inputs(True)).state == State.HIGH_ALLOWED


def test_short_gps_glitch_passes_through_but_resumes_dip_immediately():
    s = run_head_on(inputs=lambda t: Inputs(True, gps_valid=not (abs(t - 17.0) < 1e-6)))
    g = next(x for x in s if abs(x.t - 17.0) < 1e-6)
    assert g.decision.state == State.GATED_OFF and g.decision.output_high   # fail-safe pass-through
    nxt = next(x for x in s if abs(x.t - 17.1) < 1e-6)
    assert dipped(nxt) and not nxt.decision.output_high                      # no re-confirmation delay


# ------------------------------------------------------------ 2. curves
@pytest.mark.parametrize("R", [150, 300, 600, 5000])
def test_curves_dip_about_t_dip_before_crossing(R):
    s, cross = run_curve(R)
    t_dip = first_time(s, dipped)
    assert t_dip is not None
    assert cross - t_dip >= 4.5, f"R={R}: dipped only {cross - t_dip:.1f}s before crossing"
    t_rel = first_time(s, lambda x: x.t > cross and not dipped(x))
    assert t_rel is not None and t_rel - cross < 4.0


def test_parallel_curved_road_far_away_is_still_ignored():
    # Same circle, but the other vehicle is on a road 60 m further out: miss distance 60 m.
    import math
    R, v, dt = 300.0, 20.0, 0.1
    ctl = BeamController(P, own_id="own")
    w = math.degrees(v / R)
    pa, pb, dips = -0.55, 0.55, 0
    for i in range(400):
        t = i * dt
        xa, ya = R * (1 - math.cos(pa)), R * math.sin(pa)
        Rb = R + 60
        xb, yb = (R - Rb * math.cos(pb)), Rb * math.sin(pb)
        own = own_state(t, xa, ya, v, math.degrees(pa) % 360, w)
        ctl.on_packet(packet("o", t, xb, yb, v, (math.degrees(pb) + 180) % 360, True, -math.degrees(v / Rb)), own, t)
        dips += ctl.step(t, own, Inputs(True)).state == State.DIPPED
        pa += v / R * dt
        pb -= v / Rb * dt
    assert dips == 0


# ---------------------------------------------------------- 3. stuck dip
def test_oncoming_vehicle_that_u_turns_away_does_not_hold_the_veto_forever():
    ctl = BeamController(P, own_id="own")
    states = []
    for i in range(600):
        t = i * 0.1
        own = own_state(t, 0, 20 * t, 20, 0)
        y_other = 250 - 20 * t if t < 3 else 190 + 20 * (t - 3)    # U-turn at t=3, then same speed ahead
        ctl.on_packet(packet("o", t, 3.5, y_other, 20, 180 if t < 3 else 0), own, t)
        states.append((t, ctl.step(t, own, Inputs(True)).state))
    assert any(s == State.DIPPED for t, s in states if t < 3.5)
    t_free = next(t for t, s in states if t > 3.5 and s == State.HIGH_ALLOWED)
    assert t_free <= 3.0 + P.irrelevant_hold + 1.0
    assert states[-1][1] == State.HIGH_ALLOWED


def test_approaching_stopped_vehicle_still_holds_the_veto():
    """The valve must not release a vehicle we are genuinely closing on."""
    ctl = BeamController(P, own_id="own")
    for i in range(200):
        t = i * 0.1
        own = own_state(t, 0, 20 * t, 20, 0)
        ctl.on_packet(packet("o", t, 3.5, 300, 0.0, 180), own, t)   # parked facing us, 300 m ahead
        d = ctl.step(t, own, Inputs(True))
        if 10.5 < t < 14.5:                  # gap < 100 m (dip range) and we have not reached it yet
            assert d.state == State.DIPPED
        if t > 17.7:                         # passed at 15 s; 50 m gap at 20 m/s -> released ~17.5 s
            assert d.state == State.HIGH_ALLOWED


# ------------------------------------------------- 4. packet validation
def _warm_controller():
    ctl = BeamController(P, own_id="own")
    for i in range(3):
        t = i * 0.1
        ctl.on_packet(packet("o", t, 3.5, 300 - 2 * i, 20, 180), own_state(t, 0, 2 * i, 20, 0), t)
    return ctl


def test_replayed_old_packet_is_ignored():
    ctl = _warm_controller()
    before = ctl.tracks.get("o").packet
    ctl.on_packet(packet("o", 0.0, 3.5, 300, 20, 180), own_state(0.3, 0, 6, 20, 0), 0.3)
    assert ctl.tracks.get("o").packet == before
    assert ctl.stats["out_of_order"] == 1


def test_duplicate_packet_is_ignored():
    ctl = _warm_controller()
    ctl.on_packet(ctl.tracks.get("o").packet, own_state(0.3, 0, 6, 20, 0), 0.3)
    assert ctl.stats["out_of_order"] == 1


def test_too_old_and_future_packets_are_rejected():
    ctl = BeamController(P, own_id="own")
    own = own_state(10, 0, 0, 20, 0)
    ctl.on_packet(packet("a", 5.0, 3.5, 200, 20, 180), own, 10.0)     # 5 s old
    ctl.on_packet(packet("b", 12.0, 3.5, 200, 20, 180), own, 10.0)    # 2 s in the future
    assert ctl.stats["too_old"] == 1 and ctl.stats["from_future"] == 1
    assert ctl.tracks.all() == []


def test_implausible_speed_rejected():
    ctl = BeamController(P, own_id="own")
    ctl.on_packet(packet("a", 0, 3.5, 200, 300.0, 180), own_state(0, 0, 0, 20, 0), 0.0)
    assert ctl.stats["implausible_speed"] == 1


def test_teleporting_track_rejected_then_accepted_if_persistent():
    ctl = _warm_controller()
    for k, t in enumerate((0.3, 0.4)):
        ctl.on_packet(packet("o", t, 3.5, 5000, 20, 180), own_state(t, 0, 6, 20, 0), t)
        assert ctl.stats["implausible_jump"] == k + 1
    assert ctl.tracks.get("o").packet.timestamp == pytest.approx(0.2)       # still the old one
    ctl.on_packet(packet("o", 0.5, 3.5, 5000, 20, 180), own_state(0.5, 0, 8, 20, 0), 0.5)
    assert ctl.tracks.get("o").packet.timestamp == pytest.approx(0.5)       # lock-out avoided


def test_replayed_packets_cannot_move_a_dipped_vehicle_back_in_time():
    """A spoofer replays an old 'far away' packet during an encounter: the
    engaged track must not be regressed and the release must not be delayed."""
    base = run_head_on()
    t_rel_base = first_time(base, lambda x: x.t > 15.5 and not dipped(x))
    ctl = BeamController(P, own_id="own")
    ya, yb, out = -400.0, 400.0, []
    for i in range(401):
        t = round(i * 0.1, 6)
        own = own_state(t, 0, ya, 20, 0)
        ctl.on_packet(packet("other", t, 3.5, yb, 20, 180), own, t)
        if t >= 16.0:
            ctl.on_packet(packet("other", 1.0, 3.5, 380, 20, 180), own, t)   # replayed packet
        out.append((t, ctl.step(t, own, Inputs(True))))
        ya += 2.0
        yb -= 2.0
    t_rel = next(t for t, d in out if t > 15.5 and d.state != State.DIPPED)
    assert t_rel == pytest.approx(t_rel_base, abs=0.2)


# --------------------------------------------------------- override edge
def test_held_override_gesture_counts_once_from_the_rising_edge():
    s = run_head_on(params=Params(suspension_adaptive=False), inputs=lambda t: Inputs(True, override=16.0 <= t < 21.0), duration=90)
    sus = [x.t for x in s if x.decision.state == State.SUSPENDED]
    assert sus[0] == pytest.approx(16.0, abs=0.01)
    assert sus[-1] == pytest.approx(75.9, abs=0.15)         # 16 + 60, not extended by the hold


def test_second_override_after_release_restarts_the_timer():
    s = run_head_on(params=Params(suspension_adaptive=False), inputs=lambda t: Inputs(True, override=(16.0 <= t < 16.5) or (30.0 <= t < 30.5)), duration=100)
    sus = [x.t for x in s if x.decision.state == State.SUSPENDED]
    assert sus[-1] == pytest.approx(89.9, abs=0.15)          # 30 + 60


# ------------------------------------------------------ ID rotation
@pytest.mark.parametrize("rot", [14.0, 15.5, 17.0, 19.0, 20.5])
def test_pseudonym_rotation_mid_encounter_causes_no_gap(rot):
    ctl = BeamController(P, own_id="own")
    out = []
    for i in range(301):
        t = round(i * 0.1, 6)
        own = own_state(t, 0, -400 + 20 * t, 20, 0)
        vid = "A" if t < rot else "B"
        ctl.on_packet(packet(vid, t, 3.5, 400 - 20 * t, 20, 180), own, t)
        out.append((t, ctl.step(t, own, Inputs(True)).state))
    first = next(t for t, s in out if s == State.DIPPED)
    assert all(s == State.DIPPED for t, s in out if first <= t <= 20.0)
