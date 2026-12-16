"""Metrics on hand-built traces, including a case that MUST be flagged as an early release."""

import pytest

from analysis.metrics import MetricsConfig, encounters, glare_seconds, summarize
from sim.runner import Row, SimConfig, Trace
from v2v.beam_fsm import Event


def _pair_trace(release_t, clear_t=None, dip_t=25.0, dipped_until=None):
    """east (x from 0, heading 90) and west (x from 1200, heading 270) at 20 m/s each; crossing at t=30."""
    tr = Trace(SimConfig())
    dipped_until = dipped_until if dipped_until is not None else release_t
    for k in range(0, 501):
        t = round(k * 0.1, 6)
        dipped = dip_t <= t < dipped_until
        tr.rows.append(Row(t, "east", 20.0 * t, 0.0, 90.0, 20.0, not dipped, "dipped" if dipped else "high_allowed", True))
        tr.rows.append(Row(t, "west", 1200.0 - 20.0 * t, 3.2, 270.0, 20.0, not dipped, "dipped" if dipped else "high_allowed", True))
    tr.pseudonyms = {"pe": "east", "pw": "west"}
    for me, other in (("east", "pw"), ("west", "pe")):
        tr.events[me] = [Event(dip_t, "dip", other, {}),
                         Event(clear_t if clear_t is not None else release_t, "track_clear", other, {"how": "measured"}),
                         Event(release_t, "release", other, {"how": "measured"})]
    return tr


def test_normal_release_after_the_crossing_is_not_early():
    enc = encounters(_pair_trace(release_t=31.3))[0]
    for d in enc["vehicles"].values():
        assert d["early_release"] is False
        assert d["release_lag_s"] == pytest.approx(1.3)
        assert d["dip_range"] == pytest.approx(200.0, abs=1.0)
        assert d["dipped_in_time"]
    assert enc["correct_dip"] and enc["equipment"] == "both"


def test_release_before_the_crossing_IS_flagged_early():
    """Regression: the first metrics version could never report this."""
    m = summarize(_pair_trace(release_t=28.0))
    assert m["early_releases"] == 2
    # and it shows up as glare: beams are high again for the last 2 s before the pass
    assert m["glare_exposure_s"] > 0


def test_a_late_dip_is_not_counted_as_dipped_in_time():
    enc = encounters(_pair_trace(release_t=31.3, dip_t=29.0))[0]    # dips at ~40 m, required 100 m
    assert not enc["correct_dip"]
    assert all(not d["dipped_in_time"] for d in enc["vehicles"].values())


def test_same_direction_followers_are_not_counted_as_encounters():
    tr = Trace(SimConfig())
    for k in range(100):
        t = round(k * 0.1, 6)
        tr.rows.append(Row(t, "a", 20.0 * t, 0.0, 90.0, 20.0, True, "plain", False))
        tr.rows.append(Row(t, "b", 20.0 * t + 15.0, 0.0, 90.0, 20.0, True, "plain", False))   # 15 m ahead, same way
    assert encounters(tr) == []


def test_glare_counts_each_victim_once_even_with_two_sources():
    tr = Trace(SimConfig())
    mk = lambda vid, x, y, h: Row(0.0, vid, x, y, h, 20.0, True, "plain", False)
    # victim at x=100 heading west, two high-beam sources behind each other, both facing it
    tr.rows = [mk("v", 100, 0, 270), mk("s1", 0, 0, 90), mk("s2", -10, 0, 90)]
    assert glare_seconds(tr)["v"] == pytest.approx(0.1)


def test_unjustified_veto_counted_when_no_oncoming_vehicle_is_ahead():
    tr = Trace(SimConfig())
    for k in range(50):
        t = round(k * 0.1, 6)
        tr.rows.append(Row(t, "solo", 20.0 * t, 0.0, 90.0, 20.0, False, "dipped", True))
    assert summarize(tr)["veto_unjustified_s"] == pytest.approx(5.0)


def test_vehicles_on_different_levels_have_no_glare_and_are_not_an_encounter():
    """A flyover over a road: high beams pointing at each other 7 m apart in height are not glare."""
    from analysis.metrics import summarize
    from sim.runner import Row, SimConfig, Trace
    tr = Trace(SimConfig())
    for k in range(200):
        t = round(k * 0.1, 1)
        tr.rows.append(Row(t, "a", -100 + 10 * t, 0.0, 90.0, 10.0, True, "plain", False, 7.0))
        tr.rows.append(Row(t, "b", 100 - 10 * t, 8.0, 270.0, 10.0, True, "plain", False, 0.0))
    m = summarize(tr)
    assert m["glare_exposure_s"] == 0.0 and m["encounters"] == 0
    tr2 = Trace(SimConfig())
    for r in tr.rows:
        tr2.rows.append(Row(r.t, r.vid, r.x, r.y, r.heading, r.speed, r.beam_high, r.state, r.equipped, 0.0))
    m2 = summarize(tr2)
    assert m2["glare_exposure_s"] > 0 and m2["encounters"] == 1       # same geometry on one level does count
