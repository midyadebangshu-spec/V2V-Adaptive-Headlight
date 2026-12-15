"""End-to-end: SUMO + TraCI + noisy sensors + lossy channel + BeamController.
Headless, seeded. Skipped if SUMO is not installed."""

import pytest

pytest.importorskip("traci")
pytest.importorskip("sumolib")

from analysis.metrics import MetricsConfig, glare_seconds, summarize
from sim.models import ChannelConfig, SensorConfig
from sim.runner import Row, SimConfig, Trace, run


def _run(tmp_path, **kw):
    return run(SimConfig(workdir=str(tmp_path), **kw))


def test_straight_head_on_both_dip_in_time_and_release_after_the_pass(tmp_path):
    tr = _run(tmp_path, scenario="straight", seed=0)
    m = summarize(tr)
    assert m["encounters"] == 1
    assert m["correct_dip_rate"] == 1.0
    assert m["early_releases"] == 0
    assert 1.0 <= m["mean_release_lag_s"] <= 3.0
    assert 150.0 <= m["mean_dip_range_m"] <= 260.0
    # inside the system's dip range there is no glare at all
    assert m["glare_by_range_s"][200.0] < 0.5
    # decision log: each vehicle logged one dip and one MEASURED release
    for vid, evs in tr.events.items():
        assert [e.kind for e in evs if e.kind in ("dip", "release")] == ["dip", "release"]
        assert next(e for e in evs if e.kind == "release").detail["how"] == "measured"


def test_baseline_has_glare_and_no_module_activity(tmp_path):
    tr = _run(tmp_path, scenario="straight", seed=0, system=False)
    m = summarize(tr)
    assert m["glare_exposure_s"] > 5.0
    assert m["correct_dip_rate"] == 0.0
    assert tr.events == {} and all(r.state == "plain" for r in tr.rows)


def test_system_reduces_glare_versus_baseline(tmp_path):
    on = summarize(_run(tmp_path, scenario="straight", seed=1))
    off = summarize(_run(tmp_path, scenario="straight", seed=1, system=False))
    assert on["glare_exposure_s"] < off["glare_exposure_s"]
    assert on["glare_by_range_s"][150.0] == 0.0 < off["glare_by_range_s"][150.0]


def test_same_seed_is_reproducible_and_different_seed_differs(tmp_path):
    key = lambda t: [(r.t, r.vid, round(r.x, 6), r.beam_high) for r in t.rows]
    ev = lambda t: [(e.t, e.kind) for v in sorted(t.events) for e in t.events[v]]
    a = _run(tmp_path, seed=5)
    b = _run(tmp_path, seed=5)
    c = _run(tmp_path, seed=6)
    assert key(a) == key(b) and ev(a) == ev(b)
    assert [e for e in ev(a)] != [e for e in ev(c)] or key(a) != key(c)


def test_curve_scenario_dips_before_the_pass(tmp_path):
    m = summarize(_run(tmp_path, scenario="curve", seed=0))
    assert m["correct_dip_rate"] == 1.0
    assert m["early_releases"] == 0
    assert m["glare_exposure_s"] == 0.0


@pytest.mark.parametrize("loss", [0.3, 0.5])
def test_heavy_packet_loss_still_dips_and_never_releases_early(tmp_path, loss):
    for seed in (1, 2, 3):
        m = summarize(_run(tmp_path, scenario="straight", seed=seed, channel=ChannelConfig(loss_base=loss)))
        assert m["correct_dip_rate"] == 1.0, f"loss {loss} seed {seed}"
        assert m["early_releases"] == 0


def test_total_blackout_before_the_encounter_means_no_dip_no_crash(tmp_path):
    """No packets at all: the module cannot know, so it does nothing (silence is not a fault)."""
    tr = _run(tmp_path, scenario="straight", seed=0, channel=ChannelConfig(blackouts=((0.0, 100.0),)))
    assert tr.stats["packets_delivered"] == 0
    assert all(r.beam_high for r in tr.rows)


def test_blackout_mid_approach_falls_back_to_the_timer_and_still_protects(tmp_path):
    """Packets stop at 26 s (inside the dip range, before crossing at ~30 s): stay dipped, release by estimate."""
    tr = _run(tmp_path, scenario="straight", seed=0, channel=ChannelConfig(blackouts=((26.0, 100.0),)))
    m = summarize(tr)
    assert m["early_releases"] == 0
    for evs in tr.events.values():
        rel = next((e for e in evs if e.kind == "release"), None)
        assert rel is not None and rel.detail["how"] in ("fallback_timer", "extrapolation_cap")
        assert rel.t >= 29.5


# --------------------------------------------------------- metrics unit tests
def _trace(rows):
    cfg = SimConfig()
    t = Trace(cfg)
    t.rows = rows
    return t


def test_glare_requires_cone_range_and_facing():
    mk = lambda vid, x, h, high: Row(0.0, vid, x, 0.0, h, 20.0, high, "plain", False)
    # A at x=0 heading east (90), B at x=100 heading west (270): A's high beam hits B.
    assert glare_seconds(_trace([mk("A", 0, 90, True), mk("B", 100, 270, False)])) == {"B": pytest.approx(0.1)}
    # low beams: no glare counted
    assert glare_seconds(_trace([mk("A", 0, 90, False), mk("B", 100, 270, False)])) == {}
    # out of range
    assert glare_seconds(_trace([mk("A", 0, 90, True), mk("B", 900, 270, False)])) == {}
    # victim behind the source's beam (after passing): A east at x=0, B west at x=-100
    assert glare_seconds(_trace([mk("A", 0, 90, True), mk("B", -100, 270, False)])) == {}
