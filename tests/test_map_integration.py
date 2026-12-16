"""Map layer end to end in SUMO: a flyover over an opposite-direction road."""

import pytest

from sim.models import LevelSensorConfig
from sim.runner import SimConfig, run
from v2v.params import Params

MAP_ONLY = Params(level_require_physical=False)     # the map alone may rule a vehicle out
SENSORS = LevelSensorConfig(baro=True, aoa=True, baro_offset_sigma_m=0.0)


def _run(tmp_path, **kw):
    tr = run(SimConfig(workdir=str(tmp_path), **kw))
    dips = sum(1 for es in tr.events.values() for e in es if e.kind == "dip")
    gates = sum(1 for es in tr.events.values() for e in es if e.kind == "map_gate")
    return dips, gates


def fly(stacked=1.0, says=-1.0, separation=8.0):
    return (("separation", separation), ("stacked", stacked), ("map_says_stacked", says))


def test_without_a_map_the_flyover_pair_gets_a_false_dip(tmp_path):
    dips, gates = _run(tmp_path, scenario="flyover", scenario_args=fly(), use_map=False)
    assert dips >= 1 and gates == 0


def test_with_the_map_the_flyover_pair_is_ruled_out(tmp_path):
    dips, gates = _run(tmp_path, scenario="flyover", scenario_args=fly(), use_map=True, params=MAP_ONLY)
    assert dips == 0 and gates >= 1


def test_the_map_never_removes_a_real_dip_on_a_divided_road(tmp_path):
    dips, gates = _run(tmp_path, scenario="flyover", scenario_args=fly(stacked=0.0), use_map=True, params=MAP_ONLY)
    assert dips >= 1 and gates == 0


def test_a_shifted_map_is_tolerated(tmp_path):
    dips, _ = _run(tmp_path, scenario="flyover", scenario_args=fly(), use_map=True, params=MAP_ONLY, map_offset_m=10.0)
    assert dips == 0


def test_a_badly_shifted_map_falls_back_not_worse_than_geometry(tmp_path):
    """A 40 m shift cannot make the module miss a real dip on a divided road: ground roads are never gated."""
    for seed in range(3):
        dips, _ = _run(tmp_path, scenario="flyover", scenario_args=fly(stacked=0.0), use_map=True,
                       params=MAP_ONLY, map_offset_m=40.0, seed=seed)
        assert dips >= 1


def test_a_wrong_layer_tag_removes_protection_known_limitation(tmp_path):
    """Documented failure: the module trusts a map that says flyover for a divided road. If this starts dipping,
    the limitation in DESIGN_SPEC section 7 has changed and the docs must follow."""
    dips, gates = _run(tmp_path, scenario="flyover", scenario_args=fly(stacked=0.0, says=1.0), use_map=True, params=MAP_ONLY)
    assert dips == 0 and gates >= 1


def test_real_osm_flyover_too_close_for_the_map_so_geometry_decides(tmp_path):
    dips, gates = _run(tmp_path, scenario="osm_perungalathur", use_map=True, params=MAP_ONLY)
    assert dips >= 1 and gates == 0


# ---------------------------------------------------------------- combined level gate (map + barometer + angle)
def test_combined_gate_removes_the_false_dip_with_good_sensors(tmp_path):
    dips, gates = _run(tmp_path, scenario="flyover", scenario_args=fly(), use_map=True, levels=SENSORS)
    assert dips == 0 and gates >= 1


def test_physical_confirmation_is_required_by_default(tmp_path):
    """Map says flyover but the module has no barometer or antenna angle: it does not trust the map alone."""
    dips, gates = _run(tmp_path, scenario="flyover", scenario_args=fly(), use_map=True)
    assert dips >= 1 and gates == 0


def test_wrong_layer_tag_is_caught_by_the_sensors(tmp_path):
    """The failure that map-only gating cannot survive: a divided road tagged as a flyover. The sensors say
    'same level', so the dip is kept (seed fixed; the sweep gives the rate)."""
    dips, _ = _run(tmp_path, scenario="flyover", scenario_args=fly(stacked=0.0, says=1.0), use_map=True,
                   levels=LevelSensorConfig(baro=True, aoa=True))
    assert dips >= 1


def test_a_faulty_barometer_cannot_remove_a_real_dip(tmp_path):
    """Every barometer reads 10 m too high on one side only: still a divided road, and the angle sensor says level."""
    lv = LevelSensorConfig(baro=True, aoa=True, baro_bad_fraction=1.0, baro_bad_offset_m=10.0, baro_offset_sigma_m=0.0)
    dips, _ = _run(tmp_path, scenario="flyover", scenario_args=fly(stacked=0.0, says=1.0), use_map=True, levels=lv)
    assert dips >= 1
