"""Beam state machine behaviour: trigger, release, guards, override, fail-safes."""

import pytest

from v2v.beam_fsm import BeamController, Inputs, State
from v2v.params import Params
from tests.helpers import first_time, own_state, packet, run_head_on

P = Params()
CROSS_T = 20.0   # default scenario: 800 m gap closing at 40 m/s


def dipped(s):
    return s.decision.state == State.DIPPED


def test_head_on_dips_at_time_to_crossing_and_releases_after_allowance():
    s = run_head_on()
    t_dip = first_time(s, dipped)
    # d_dip = max(100, 40*5) = 200 m -> t_cross 5 s -> t = 15 s (+ confirmation delay)
    assert 14.9 <= t_dip <= 15.4
    assert all(not x.decision.output_high for x in s if dipped(x))
    t_rel = first_time(s, lambda x: x.t > t_dip and not dipped(x))
    # crossing at 20 s, allowance = max(1.0, 50/40) = 1.25 s
    assert CROSS_T + 1.2 <= t_rel <= CROSS_T + 1.6
    assert s[-1].decision.output_high


def test_dip_range_scales_with_closing_speed():
    fast = run_head_on(own_speed=30, other_speed=30)   # closing 60 -> d_dip 300 m
    slow = run_head_on(own_speed=15, other_speed=15)   # closing 30 -> d_dip 150 m
    rf = next(s.range for s in fast if dipped(s))
    rs = next(s.range for s in slow if dipped(s))
    assert rf == pytest.approx(300, abs=15)
    assert rs == pytest.approx(150, abs=15)


def test_single_packet_does_not_confirm():
    p = Params(n_confirm=2)
    ctl = BeamController(p)
    own = own_state(0, 0, 0, 20, 0)
    ctl.on_packet(packet("o", 0, 3.5, 150, 20, 180), own, 0)
    assert ctl.step(0, own, Inputs(True)).state == State.HIGH_ALLOWED
    ctl.on_packet(packet("o", 0.1, 3.5, 146, 20, 180), own_state(0.1, 0, 2, 20, 0), 0.1)
    assert ctl.step(0.1, own_state(0.1, 0, 2, 20, 0), Inputs(True)).state == State.DIPPED


def test_same_direction_vehicle_never_dips():
    ctl = BeamController(P)
    for i in range(100):
        t = i * 0.1
        own = own_state(t, 0, 20 * t, 20, 0)
        ctl.on_packet(packet("o", t, 0, 20 * t + 60, 15, 0), own, t)   # slower, ahead, same way
        assert ctl.step(t, own, Inputs(True)).state != State.DIPPED


def test_parallel_road_beyond_lateral_limit_is_ignored():
    s = run_head_on(lateral=60.0)
    assert not any(dipped(x) for x in s)


def test_veto_only_never_turns_high_on():
    s = run_head_on(inputs=lambda t: Inputs(request_high=False))
    assert not any(x.decision.output_high for x in s)


def test_driver_selecting_high_mid_encounter_is_still_vetoed():
    s = run_head_on(inputs=lambda t: Inputs(request_high=t > 16))
    during = [x for x in s if 16 < x.t < 20]
    assert during and all(dipped(x) and not x.decision.output_high for x in during)


# ------------------------------------------------------------------- gates
def test_daylight_gates_system_off_and_passes_through():
    s = run_head_on(inputs=lambda t: Inputs(True, ambient_lux=10000))
    assert all(x.decision.state == State.GATED_OFF and x.decision.output_high for x in s)


def test_low_speed_gate():
    s = run_head_on(own_speed=5, other_speed=5)    # 18 km/h < 40 km/h gate
    assert all(x.decision.state == State.GATED_OFF for x in s)


def test_module_fault_and_gps_invalid_pass_through():
    for kw in ({"module_ok": False}, {"gps_valid": False}):
        s = run_head_on(inputs=lambda t, kw=kw: Inputs(True, **kw))
        assert all(x.decision.state == State.GATED_OFF and x.decision.output_high for x in s)


# --------------------------------------------------------- release / guards
def test_unpassed_track_is_not_released_by_timer_alone():
    """Opening-range guard: timer expiry while the vehicle is still approaching
    must NOT restore high beam."""
    ctl = BeamController(P)
    own = own_state(0, 0, 0, 20, 0)
    for i in range(3):
        ctl.on_packet(packet("o", i * 0.1, 3.5, 150 - 4 * i, 20, 180), own_state(i * 0.1, 0, 2 * i, 20, 0), i * 0.1)
        ctl.step(i * 0.1, own_state(i * 0.1, 0, 2 * i, 20, 0), Inputs(True))
    track = ctl.tracks.engaged()[0]
    track.release_time = 0.0                       # force the timer to be long expired
    t = 0.3
    ctl.on_packet(packet("o", t, 3.5, 150 - 12, 20, 180), own_state(t, 0, 6, 20, 0), t)
    track.release_time = 0.0
    d = ctl.step(t, own_state(t, 0, 6, 20, 0), Inputs(True))
    assert d.state == State.DIPPED and not d.output_high


def test_vehicle_that_stops_before_crossing_keeps_us_dipped():
    """Other vehicle brakes to a stop well ahead. We approach slowly; never
    restore while it is still ahead and we are still closing."""
    s = run_head_on(
        start_gap=600, own_speed=10, other_speed=10,
        other_speed_fn=lambda t: max(0.0, 10 - 2.5 * (t - 10)) if t > 10 else 10,
        duration=30,
    )
    # After the other vehicle has stopped (t>=14), we are still approaching it.
    ref = [x for x in s if 14 <= x.t <= 25 and x.range > 20]
    assert ref and all(dipped(x) or x.decision.state == State.GATED_OFF for x in ref)


def test_lost_track_stays_dipped_then_releases_by_dead_reckoned_timer():
    # Packets stop at t=16.0 (before crossing at 20.0).
    s = run_head_on(deliver=lambda t: t < 16.0)
    assert all(dipped(x) for x in s if 16.2 <= x.t <= 20.0)      # silent but still dipped
    t_rel = first_time(s, lambda x: x.t > 17 and not dipped(x))
    assert t_rel is not None
    assert CROSS_T <= t_rel <= CROSS_T + 2.5                     # dead-reckoned crossing + allowance


def test_lost_track_is_capped_by_max_extrapolate():
    p = Params(max_extrapolate=3.0)
    s = run_head_on(params=p, deliver=lambda t: t < 16.0)
    t_rel = first_time(s, lambda x: x.t > 17 and not dipped(x))
    assert t_rel is not None and t_rel <= 16.0 + 3.0 + 0.3


def test_silence_with_no_track_is_not_a_fault():
    ctl = BeamController(P)
    for i in range(50):
        d = ctl.step(i * 0.1, own_state(i * 0.1, 0, 0, 20, 0), Inputs(True))
        assert d.state == State.HIGH_ALLOWED and d.output_high


def test_diverging_vehicle_released_by_backstop():
    """Other vehicle turns away: starts oncoming then recedes laterally; the
    backstop releases once range > d_restore and opening for hold_time."""
    p = Params()
    ctl = BeamController(p, own_id="own")
    states = []
    for i in range(0, 400):
        t = i * 0.1
        own = own_state(t, 0, 20 * t, 20, 0)
        if t < 3:   # oncoming, 150 m ahead closing at 40 m/s -> dips
            y = 20 * t + 150 - 20 * t * 1.0
            pkt = packet("o", t, 3.5, y, 20, 180)
        else:       # heads off perpendicular (east) at 20 m/s from where it was
            y0 = 20 * 3 + 150 - 20 * 3
            pkt = packet("o", t, 3.5 + 20 * (t - 3), y0, 20, 90)
        ctl.on_packet(pkt, own, t)
        states.append((t, ctl.step(t, own, Inputs(True)).state))
    assert any(s == State.DIPPED for _, s in states)
    assert states[-1][1] == State.HIGH_ALLOWED


def test_release_waits_for_every_engaged_track():
    ctl = BeamController(P, own_id="own")
    last = None
    for i in range(0, 300):
        t = i * 0.1
        own = own_state(t, 0, 20 * t, 20, 0)
        ya = 20 * t
        # vehicle 1 crosses at t=10; vehicle 2 crosses at t=14
        ctl.on_packet(packet("v1", t, 3.5, 400 - 20 * t, 20, 180), own, t)
        ctl.on_packet(packet("v2", t, 3.5, 560 - 20 * t, 20, 180), own, t)
        d = ctl.step(t, own, Inputs(True))
        if 10.0 < t < 13.9:
            assert d.state == State.DIPPED       # v1 passed, v2 still holds the veto
        last = d
    assert last.state == State.HIGH_ALLOWED


# ----------------------------------------------------------------- override
def test_override_suspends_for_60s_and_driver_gets_high():
    def inputs(t):
        return Inputs(True, override=(abs(t - 16.0) < 1e-6))
    s = run_head_on(params=Params(suspension_adaptive=False), inputs=inputs, duration=90)   # fixed-clock mode
    assert dipped(next(x for x in s if abs(x.t - 15.9) < 1e-6))
    after = [x for x in s if 16.0 <= x.t < 76.0]
    assert all(x.decision.state == State.SUSPENDED and x.decision.output_high for x in after)
    assert after[0].decision.suspended_remaining == pytest.approx(60, abs=0.2)
    assert s[-1].decision.state == State.HIGH_ALLOWED      # resumed, no vehicle left


def test_no_override_means_no_suspension():
    s = run_head_on(inputs=lambda t: Inputs(True, override=False))
    assert not any(x.decision.state == State.SUSPENDED for x in s)


def test_suspension_expiry_mid_encounter_dips_immediately():
    # Override just before the first encounter with a 6 s suspension, expiring
    # while the other vehicle is still inside the dip range.
    p = Params(suspension_s=6.0)
    s = run_head_on(params=p, inputs=lambda t: Inputs(True, override=abs(t - 12.0) < 1e-6))
    t_dip = first_time(s, dipped)
    assert t_dip is not None and 17.9 <= t_dip <= 18.4         # 12 + 6 = 18, immediate


def test_suspension_length_zero_is_effectively_off():
    p = Params(suspension_s=0.0)
    s = run_head_on(params=p, inputs=lambda t: Inputs(True, override=abs(t - 16.0) < 1e-6))
    assert dipped(next(x for x in s if abs(x.t - 16.2) < 1e-6))


def test_override_ignored_while_gated():
    ctl = BeamController(P)
    d = ctl.step(0, own_state(0, 0, 0, 2, 0), Inputs(True, override=True))   # too slow -> gated
    assert d.state == State.GATED_OFF
    d = ctl.step(1, own_state(1, 0, 0, 20, 0), Inputs(True))
    assert d.state == State.HIGH_ALLOWED                                    # no hidden suspension


# ----------------------------------- measured release (primary) vs timer (fallback)
def _stops_after_crossing(t):
    return 20.0 if t < 20.0 else 0.0   # other vehicle stops right after the pass


def test_alive_track_release_uses_measured_separation_not_the_timer():
    """Packets keep arriving. The other vehicle stops just after passing, so the
    gap opens slowly (20 m/s, not 40). The crossing-time timer assumed 40 m/s
    and would release at ~21.25 s (25 m gap). Measured separation must wait for
    the real 50 m gap, at ~22.5 s."""
    s = run_head_on(other_speed_fn=_stops_after_crossing)
    t_rel = first_time(s, lambda x: x.t > 20.5 and not dipped(x))
    assert 22.3 <= t_rel <= 22.9


def test_lost_track_falls_back_to_the_crossing_time_timer():
    """Same scenario, but packets stop at 20.2 s. With no measurements the
    module can only use the estimate (crossing + allowance = ~21.25 s)."""
    s = run_head_on(other_speed_fn=_stops_after_crossing, deliver=lambda t: t <= 20.2)
    t_rel = first_time(s, lambda x: x.t > 20.5 and not dipped(x))
    assert 21.2 <= t_rel <= 21.8


def test_floor_holds_even_if_separation_is_already_large():
    """allowance_floor still applies after the crossing (GPS error at the pass)."""
    p = Params(gap_needed=1.0, allowance_floor=1.0)
    s = run_head_on(params=p)
    t_rel = first_time(s, lambda x: x.t > 20.0 and not dipped(x))
    assert 20.95 <= t_rel <= 21.4
