"""Level gate: fusion of the barometer and antenna-angle sources, and the map-AND-physical rule."""

import math

import pytest

from v2v import levelgate as lg
from v2v.params import Params

P = Params()


def feed(n, own, other, aoa_dz=None, rng=100.0, state=None, p=P):
    st = state or lg.LevelState()
    v = None
    for _ in range(n):
        aoa = None if aoa_dz is None else math.degrees(math.atan2(aoa_dz, rng))
        v = lg.update(st, p, own, other, aoa, rng)
    return v, st


def test_nothing_known_is_unknown():
    v, _ = feed(20, None, None)
    assert v.physical == lg.UNKNOWN


def test_too_few_samples_says_nothing():
    v, _ = feed(P.level_min_samples - 1, 0.0, 7.0)
    assert v.baro == lg.UNKNOWN and v.physical == lg.UNKNOWN


def test_barometer_separated_and_level():
    assert feed(8, 0.0, 7.0)[0].physical == lg.SEPARATED
    assert feed(8, 0.0, -7.0)[0].physical == lg.SEPARATED          # below counts too
    assert feed(8, 0.0, 0.5)[0].physical == lg.LEVEL
    assert feed(8, 0.0, 3.0)[0].physical == lg.UNKNOWN              # between the two thresholds


def test_angle_source_only_inside_its_range():
    v, st = feed(10, None, None, aoa_dz=7.0, rng=P.level_aoa_max_range_m + 50)
    assert v.aoa == lg.UNKNOWN and len(st.aoa) == 0
    v, _ = feed(10, None, None, aoa_dz=7.0, rng=100.0)
    assert v.aoa == lg.SEPARATED


def test_any_level_vote_wins():
    """Barometer says separated, angle says level: the contradiction means 'level' (doubt -> dip)."""
    st = lg.LevelState()
    v = None
    for _ in range(10):
        v = lg.update(st, P, 0.0, 7.0, math.degrees(math.atan2(0.3, 100.0)), 100.0)
    assert v.baro == lg.SEPARATED and v.aoa == lg.LEVEL and v.physical == lg.LEVEL


def test_opposite_sides_do_not_confirm():
    st = lg.LevelState()
    v = None
    for _ in range(10):
        v = lg.update(st, P, 0.0, 7.0, math.degrees(math.atan2(-7.0, 100.0)), 100.0)    # baro: above, angle: below
    assert v.physical == lg.UNKNOWN


def test_median_ignores_a_single_outlier():
    st = lg.LevelState()
    for i in range(10):
        v = lg.update(st, P, 0.0, 7.0 if i != 4 else 0.0, None, 100.0)
    assert v.physical == lg.SEPARATED


@pytest.mark.parametrize("map_sep,phys,require,expect", [
    (True, lg.SEPARATED, True, True),
    (True, lg.UNKNOWN, True, False),      # map alone is not enough
    (True, lg.LEVEL, True, False),
    (False, lg.SEPARATED, True, False),   # sensors alone are not enough
    (True, lg.UNKNOWN, False, True),      # map-only mode: unsure sensors do not block
    (True, lg.LEVEL, False, False),       # but a 'level' vote always blocks
    (False, lg.SEPARATED, False, False),
])
def test_gate_truth_table(map_sep, phys, require, expect):
    v = lg.LevelVerdict(phys, phys, phys, None, None)
    assert lg.gate_allows(map_sep, v, Params(level_require_physical=require), True) is expect
