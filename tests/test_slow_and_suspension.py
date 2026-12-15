"""Standoff / slow encounters (d_min 150 m, facing vehicle below the low-speed gate) and the
adaptive (encounter-based) override suspension."""

import pytest

from tests.helpers import own_state, packet, run_head_on
from v2v.beam_fsm import BeamController, Inputs, State
from v2v.params import Params


def _dipped(x):
    return x.decision.state == State.DIPPED


# ------------------------------------------------------------ standoff and slow closing
def _standoff(gap, own_speed=0.0, other_speed=0.0, duration=20.0, lateral=2.0):
    """Both stopped (or crawling), facing each other `gap` m apart."""
    ctl = BeamController(Params(), own_id="own")
    out = []
    for i in range(int(duration / 0.1) + 1):
        t = round(i * 0.1, 6)
        own = own_state(t, 0.0, 0.0, own_speed, 0.0)
        ctl.on_packet(packet("other", t, lateral, gap, other_speed, 180.0), own, t)
        out.append(ctl.step(t, own, Inputs(True)))
    return out


def test_standoff_at_120m_dips_although_both_are_stopped_and_below_the_speed_gate():
    d = _standoff(120.0)
    assert d[-1].state == State.DIPPED and not d[-1].output_high


def test_standoff_beyond_d_min_does_not_dip():
    assert all(x.output_high for x in _standoff(220.0))


def test_a_stopped_vehicle_facing_but_far_off_the_lane_is_ignored():
    assert all(x.output_high for x in _standoff(120.0, lateral=40.0))


def test_low_speed_gate_still_applies_when_nothing_faces_us():
    ctl = BeamController(Params(), own_id="own")
    d = None
    for i in range(50):
        t = round(i * 0.1, 6)
        d = ctl.step(t, own_state(t, 0.0, 0.0, 3.0, 0.0), Inputs(True))
    assert d.state == State.GATED_OFF and d.output_high


def test_slow_closing_encounter_dips_at_d_min_not_100m():
    # closing at only 8 m/s: the time rule (5 s = 40 m) is far away, the range floor decides
    s = run_head_on(own_speed=4.0, other_speed=4.0, start_gap=600.0, lateral=3.0, duration=60.0,
                    params=Params(v_min=0.0))
    first = next(x for x in s if _dipped(x))
    assert first.range == pytest.approx(150.0, abs=3.0)


def test_veto_is_released_after_the_standoff_vehicle_drives_off_and_passes():
    # own stopped; the other car, 100 m ahead, drives past (head-on, offset 3 m)
    s = run_head_on(own_speed=0.0, other_speed=10.0, start_gap=200.0, lateral=3.0, duration=40.0,
                    params=Params())
    assert any(_dipped(x) for x in s)
    assert s[-1].decision.output_high                      # high beam back (pass-through below the speed gate)


# ------------------------------------------------------------ adaptive suspension
def _override_run(t_press, duration=60.0, **kw):
    return run_head_on(inputs=lambda t: Inputs(True, override=abs(t - t_press) < 1e-6), duration=duration, **kw)


def test_adaptive_suspension_ends_when_the_overridden_vehicle_has_passed():
    s = _override_run(16.0)                               # crossing at ~20 s (800 m, 40 m/s)
    sus = [x.t for x in s if x.decision.state == State.SUSPENDED]
    assert sus[0] == pytest.approx(16.0, abs=0.01)
    assert 20.0 < sus[-1] < 24.0                          # not 60 s
    assert s[-1].decision.state == State.HIGH_ALLOWED


def test_adaptive_suspension_holds_at_least_the_floor_when_nothing_is_tracked():
    ctl = BeamController(Params(), own_id="own")
    states = {}
    for i in range(300):
        t = round(i * 0.1, 6)
        d = ctl.step(t, own_state(t, 0.0, 0.0, 20.0, 0.0), Inputs(True, override=abs(t - 10.0) < 1e-6))
        states[t] = d.state
    sus = [t for t, st in states.items() if st == State.SUSPENDED]
    assert sus[0] == pytest.approx(10.0) and sus[-1] == pytest.approx(14.9, abs=0.15)


def test_a_vehicle_that_was_not_tracked_at_override_time_re_engages_at_once():
    """Own vehicle stands still. A (tracked at the override) is still 1000+ m away and stays ahead;
    B appears later. Suspension must end when B triggers, not run to the 60 s cap."""
    ctl = BeamController(Params(v_min=0.0), own_id="own")
    out = []
    for i in range(900):
        t = round(i * 0.1, 6)
        own = own_state(t, 0.0, 0.0, 0.0, 0.0)
        ctl.on_packet(packet("A", t, 2.0, 2000.0 - 20.0 * t, 20.0, 180.0), own, t)
        if t >= 30.0:
            ctl.on_packet(packet("B", t, 2.0, 500.0 - 20.0 * (t - 30.0), 20.0, 180.0), own, t)
        d = ctl.step(t, own, Inputs(True, override=abs(t - 10.0) < 1e-6))
        out.append((t, d))
    assert all(d.state == State.SUSPENDED for t, d in out if 10.0 <= t < 45.0)
    first_dip = next(t for t, d in out if d.state == State.DIPPED)
    assert 46.0 < first_dip < 49.0                         # B at about d_min (150 m), far before the 70 s cap
    assert any(e.kind == "suspension_end" and e.detail["how"] == "new_vehicle" for e in ctl.events)


def test_suspension_is_capped_by_suspension_s():
    # the overridden vehicle stays ahead and never passes within the run: the cap ends it
    s = _override_run(16.0, params=Params(suspension_s=8.0, v_min=0.0), other_speed=1.0, own_speed=2.0,
                      start_gap=600.0, duration=40.0)
    sus = [x.t for x in s if x.decision.state == State.SUSPENDED]
    assert sus[0] == pytest.approx(16.0, abs=0.01) and sus[-1] == pytest.approx(23.9, abs=0.15)


def test_fixed_clock_mode_is_still_available():
    s = _override_run(16.0, duration=90.0, params=Params(suspension_adaptive=False))
    sus = [x.t for x in s if x.decision.state == State.SUSPENDED]
    assert sus[-1] == pytest.approx(75.9, abs=0.15)
