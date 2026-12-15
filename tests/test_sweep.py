"""Sweep statistics (pure) and the traffic scenario (SUMO)."""

import pytest

from sim.sweep import aggregate, mean_ci


def test_mean_ci_matches_hand_calculation():
    m, h = mean_ci([1.0, 2.0, 3.0])                 # mean 2, sd 1, t(2) = 4.303
    assert m == pytest.approx(2.0)
    assert h == pytest.approx(4.303 / 3 ** 0.5, rel=1e-6)


def test_mean_ci_handles_single_and_missing_samples():
    assert mean_ci([5.0]) == (5.0, None)
    assert mean_ci([None, 4.0, None]) == (4.0, None)
    assert mean_ci([]) == (None, None)


def _row(p, seed, glare, both=0, enc=10):
    eq = {"both": {"encounters": both}, "one": {"encounters": 0}, "none": {"encounters": enc - both}}
    return {"penetration": p, "seed": seed, "glare_200_s": glare, "glare_400_s": glare, "encounters": enc,
            "by_equipment": eq, "correct_dip_rate": both / enc, "early_releases": 0,
            "veto_unjustified_s": 0.0, "mean_release_lag_s": None, "mean_dip_range_m": None}


def test_aggregate_pairs_each_run_with_its_own_seed_baseline():
    rows = [_row(0.0, 0, 100.0), _row(0.0, 1, 200.0), _row(0.5, 0, 50.0, 3), _row(0.5, 1, 160.0, 3)]
    agg = {e["penetration"]: e for e in aggregate(rows)}
    # seed 0: 1 - 50/100 = 50%; seed 1: 1 - 160/200 = 20%  -> mean 35%
    assert agg[0.5]["reduction"][0] == pytest.approx(0.35)
    assert agg[0.0]["reduction"][0] == pytest.approx(0.0)
    assert agg[0.5]["share_both_equipped"][0] == pytest.approx(0.3)


pytest.importorskip("traci")

from analysis.metrics import summarize                      # noqa: E402
from sim.runner import SimConfig, run                       # noqa: E402

SMALL = (("per_direction", 5), ("mean_headway_s", 8.0))


def _equipped_ids(trace):
    return {r.vid for r in trace.rows if r.equipped}


def test_equipment_is_nested_across_penetration_levels(tmp_path):
    lo = run(SimConfig(scenario="traffic", seed=4, penetration=0.3, scenario_args=SMALL, workdir=str(tmp_path)))
    hi = run(SimConfig(scenario="traffic", seed=4, penetration=0.7, scenario_args=SMALL, workdir=str(tmp_path)))
    assert _equipped_ids(lo) <= _equipped_ids(hi)
    assert 0 < len(_equipped_ids(lo)) < len(_equipped_ids(hi)) < 10


def test_traffic_is_identical_whatever_the_beams_do(tmp_path):
    a = run(SimConfig(scenario="traffic", seed=4, system=False, scenario_args=SMALL, workdir=str(tmp_path)))
    b = run(SimConfig(scenario="traffic", seed=4, penetration=1.0, scenario_args=SMALL, workdir=str(tmp_path)))
    pos = lambda t: [(r.t, r.vid, round(r.x, 6), round(r.y, 6)) for r in t.rows]
    assert pos(a) == pos(b)


def test_traffic_full_equipment_beats_baseline_and_never_releases_early(tmp_path):
    base = summarize(run(SimConfig(scenario="traffic", seed=4, system=False, scenario_args=SMALL, workdir=str(tmp_path))))
    full = summarize(run(SimConfig(scenario="traffic", seed=4, penetration=1.0, scenario_args=SMALL, workdir=str(tmp_path))))
    assert base["encounters"] == full["encounters"] > 10
    assert full["glare_by_range_s"][200.0] < 0.25 * base["glare_by_range_s"][200.0]
    assert full["early_releases"] == 0
    assert full["correct_dip_rate"] > 0.9
    assert full["encounters_by_equipment"]["both"]["encounters"] == full["encounters"]


def test_one_equipped_vehicle_cannot_protect_an_unequipped_partner(tmp_path):
    """The network effect: with half the fleet equipped, encounters where only ONE vehicle
    has the module get no timely dip at all (it never receives the other's packets)."""
    m = summarize(run(SimConfig(scenario="traffic", seed=4, penetration=0.5, scenario_args=SMALL, workdir=str(tmp_path))))
    eq = m["encounters_by_equipment"]
    assert eq["one"]["encounters"] > 0 and eq["one"]["correct_dip_rate"] == 0.0
    assert eq["none"]["encounters"] + eq["one"]["encounters"] > 0
