"""Driver impatience, spoof packets, overridden-source glare, and the whole scenario suite."""

import random

import pytest

from analysis.metrics import summarize
from sim.models import Driver, DriverConfig, Spoof
from sim.runner import Row, SimConfig, Trace, _spoof_packet


def test_impatient_driver_overrides_only_after_a_sustained_idle_veto():
    d = Driver(random.Random(0), DriverConfig(impatient_s=1.0))
    pressed = [d.wants_override(True, None, 0.1) for _ in range(12)]
    assert pressed.index(True) == 9                      # on the 10th step = 1.0 s
    assert not any(d.wants_override(True, 150.0, 0.1) for _ in range(30))   # a real oncoming car: no override
    d2 = Driver(random.Random(0), DriverConfig(impatient_s=1.0))
    for _ in range(9):
        d2.wants_override(True, None, 0.1)
    d2.wants_override(False, None, 0.1)                  # veto ended: timer resets
    assert not any(d2.wants_override(True, None, 0.1) for _ in range(9))


def test_patient_driver_never_overrides():
    d = Driver(random.Random(0), DriverConfig())
    assert not any(d.wants_override(True, None, 0.1) for _ in range(1000))


def test_moving_phantom_is_kinematically_consistent_and_static_is_not():
    sp = Spoof("moving", 10.0, 20.0, x=800.0, heading=270.0, speed=20.0)
    a, b = _spoof_packet(sp, 12.0, 0, []), _spoof_packet(sp, 13.0, 0, [])
    assert b.lat != a.lat or b.lon != a.lon
    assert a.speed == 20.0 and a.heading == 270.0
    st = _spoof_packet(Spoof("static", 10.0, 20.0), 12.0, 0, [])
    st2 = _spoof_packet(Spoof("static", 10.0, 20.0), 15.0, 0, [])
    assert (st.lat, st.lon) == (st2.lat, st2.lon) and st.speed == 20.0     # claims to move, never does
    assert _spoof_packet(Spoof("fast", 10.0, 20.0), 12.0, 0, []).speed > 70.0
    assert _spoof_packet(Spoof("replay", 10.0, 20.0), 12.0, 0, []) is None


def test_glare_from_an_overridden_source_is_counted_separately():
    tr = Trace(SimConfig())
    for k in range(10):
        t = k * 0.1
        tr.rows.append(Row(t, "src", 0.0, 0.0, 90.0, 20.0, True, "suspended", True))
        tr.rows.append(Row(t, "vic", 100.0, 0.0, 270.0, 20.0, True, "high_allowed", True))
    m = summarize(tr)
    assert m["glare_from_overridden_s"] == pytest.approx(1.0)
    assert m["glare_exposure_s"] >= m["glare_from_overridden_s"]


pytest.importorskip("traci")

from sim.suite import run_suite   # noqa: E402


def test_every_scenario_in_the_suite_meets_its_expectation_or_reproduces_its_limitation():
    rows = run_suite(workers=2)
    bad = [(r["case"], r["status"], r["note"]) for r in rows if r["status"] not in ("PASS", "LIMITATION (reproduced)")]
    assert not bad, bad
    assert {r["status"] for r in rows} == {"PASS", "LIMITATION (reproduced)"}
    assert all(r["early_releases"] == 0 for r in rows)
