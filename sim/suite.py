"""Scenario suite and override sweep.

    python -m sim.suite                 # every scenario: system vs no-system, with pass/fail expectations
    python -m sim.suite --override-sweep --seeds 8 --workers 3
    python -m sim.suite --list          # the case names
    python -m sim.suite --gui all       # watch every case in sumo-gui, one after another (or --gui CASE_NAME)

Each case runs twice (system, and nobody equipped) on the same seed. A case is one of:
  'expect'      the behaviour the design promises; FAIL if it does not hold
  'limitation'  a failure case we KNOW about; the check asserts it still reproduces, so a
                reported limitation cannot silently disappear or get worse unnoticed.
Simulation only. Glare numbers use the placeholder geometric proxy (200 m range here).
"""

import argparse
import json
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
from typing import Callable, Dict, List, Optional, Tuple

from analysis.metrics import summarize
from sim.models import ChannelConfig, DriverConfig, LevelSensorConfig, Spoof
from sim.runner import SimConfig, run
from v2v.params import Params
from sim.sweep import mean_ci, _fmt

G = 200.0   # glare range used in the suite table [P]
REJECT_KEYS = ("too_old", "from_future", "implausible_speed", "out_of_order", "implausible_jump")


@dataclass(frozen=True)
class Case:
    name: str
    kind: str                                  # 'expect' | 'limitation'
    cfg: Dict                                  # SimConfig fields
    check: Callable[[dict, dict], Tuple[bool, str]]
    what: str


def _release_after_dip(r: dict, vid: str = "east") -> Optional[float]:
    dips = [e[1] for e in r["events"] if e[0] == vid and e[2] == "dip"]
    rels = [e[1] for e in r["events"] if e[0] == vid and e[2] == "release"]
    if not dips or not rels:
        return None
    return min(rels, key=lambda t: abs(t - dips[0]) if t >= dips[0] else 1e9) - dips[0]


def _g(r):
    return r["m"]["glare_by_range_s"][G]


def _protects(frac=0.1):
    def f(r, b):
        ok = r["m"]["early_releases"] == 0 and _g(r) <= frac * max(_g(b), 1e-9) and r["m"]["overall_dips"] > 0
        return ok, f"glare {_g(r):.1f} s vs {_g(b):.1f} s baseline, early releases {r['m']['early_releases']}"
    return f


def _no_dip(r, b):
    return r["m"]["overall_dips"] == 0, f"dips {r['m']['overall_dips']}, glare {_g(r):.1f} s"


def _brake(r, b):
    ok = r["m"]["early_releases"] == 0 and _g(r) <= 0.4 * _g(b) and r["m"]["overall_dips"] >= 2
    return ok, (f"glare {_g(r):.1f} s vs {_g(b):.1f} s baseline; the remaining glare is the time before the "
                f"150 m dip distance, when the closing speed is low")


def _standoff(r, b):
    ok = r["m"]["early_releases"] == 0 and _g(r) <= 0.15 * _g(b) and r["m"]["overall_dips"] >= 2
    return ok, f"both dip below 150 m although stopped: glare {_g(r):.1f} s vs {_g(b):.1f} s baseline"


def _turnoff(r, b):
    t = _release_after_dip(r)
    return (t is not None and t < 12.0 and r["m"]["early_releases"] == 0), \
        f"veto held {t if t is None else round(t, 1)} s, released after the turn-off"


def _dropout_after(r, b):
    how = [e[3] for e in r["events"] if e[0] == "east" and e[2] == "release"]
    ok = r["m"]["early_releases"] == 0 and bool(how) and all(h in ("fallback_timer", "extrapolation_cap") for h in how)
    return ok, f"released via {how}, early releases {r['m']['early_releases']}, glare {_g(r):.1f} s"


def _dropout_before(r, b):
    ok = r["m"]["overall_dips"] == 0 and _g(r) >= 0.9 * _g(b)
    return ok, f"link down for the whole approach: dips {r['m']['overall_dips']}, glare {_g(r):.1f} s = baseline"


def _spoof_moving(r, b):
    t = _release_after_dip(r)
    return (r["m"]["overall_dips"] == 1 and t is not None and t < 10), \
        f"one forced dip, low beam for {t if t is None else round(t, 1)} s, then released; a consistent phantom is indistinguishable from a real car"


def _spoof_static(r, b):
    rel = [e[1] for e in r["events"] if e[0] == "east" and e[2] == "release"]
    return (r["m"]["overall_dips"] == 1 and bool(rel) and rel[0] <= 40.0 + 5.0), \
        f"forced dip, cleared {rel[0] - 40.0 if rel else float('nan'):.1f} s after the attacker stopped"


def _rejected(r, b):
    n = sum(r["stats"].get(k, 0) for k in REJECT_KEYS)
    return (r["m"]["overall_dips"] == 0 and n > 0), f"{n} packets rejected, no dip"


def _replay(r, b):
    n = sum(r["stats"].get(k, 0) for k in REJECT_KEYS)
    ok = n > 0 and r["m"]["early_releases"] == 0 and _g(r) <= 0.1 * max(_g(b), 1e-9)
    return ok, f"{n} replayed packets rejected; the encounter is still handled (glare {_g(r):.1f} s vs {_g(b):.1f} s)"


def _loss(r, b):
    ok = r["m"]["early_releases"] == 0 and r["m"]["overall_dips"] > 0 and _g(r) <= 0.2 * max(_g(b), 1e-9)
    return ok, f"glare {_g(r):.1f} s vs {_g(b):.1f} s baseline at the stated loss"


def _fly(**kw):
    sensors = kw.pop("sensors", None)       # None = map only; else ('baro',), ('aoa',) or both
    sigma = kw.pop("sigma", 0.0)             # barometer per-unit offset, 1 sigma, m
    args = (("separation", kw.pop("separation", 8.0)), ("stacked", kw.pop("stacked", 1.0)),
            ("map_says_stacked", kw.pop("says", -1.0)))
    cfg = {"scenario": "flyover", "scenario_args": args, "use_map": kw.pop("use_map", True), **kw}
    if sensors is None:
        cfg["params"] = Params(level_require_physical=False)      # the map alone may gate
    else:
        cfg["levels"] = LevelSensorConfig(baro="baro" in sensors, aoa="aoa" in sensors, baro_offset_sigma_m=sigma)
    return cfg


def _map_removes_false_dip(r, b):
    ok = r["m"]["overall_dips"] == 0 and r["m"]["early_releases"] == 0
    return ok, (f"dips {r['m']['overall_dips']}, unjustified veto {r['m']['veto_unjustified_s']:.1f} s (the pair is on "
                f"different levels, so no glare is counted and any dip is a false one)")


def _geometry_false_dip(r, b):
    return r["m"]["overall_dips"] >= 1, (f"dips {r['m']['overall_dips']}, unjustified veto {r['m']['veto_unjustified_s']:.1f} s: with no map the module "
                                         f"dips for a vehicle on another level (a false dip, the harmless direction)")


def _map_wrong_tag(r, b):
    return r["m"]["overall_dips"] == 0 and _g(b) > 0, (
        f"dips {r['m']['overall_dips']}, baseline glare {_g(b):.1f} s: the road is a divided carriageway but the map "
        f"says flyover, so the module trusts the map and does not dip (protection lost)")


def _wrong_tag_gated(r, b):
    ok = r["m"]["overall_dips"] >= 2 and r["m"]["early_releases"] == 0 and _g(r) < 0.8 * _g(b)
    return ok, (f"dips {r['m']['overall_dips']}, glare {_g(r):.1f} s vs {_g(b):.1f} s baseline: the dip is KEPT but late. "
                f"The antenna angle that overturns the wrong map only works inside 150 m and needs a few packets, "
                f"so the module dips at about 124 m instead of 200 m (one seed, measured), later than with a correct map but still beyond the 100 m the metric requires")


def _osm_real(r, b):
    return r["m"]["overall_dips"] >= 1, (
        f"dips {r['m']['overall_dips']}: the real flyover is only ~8 m from a two-way road in plan, which neither "
        f"position nor heading can separate, so the map stays unsure and geometry (a false dip) decides")


def _ev(kind):
    return {"scenario": "events", "scenario_args": (("kind", kind),)}


CASES: List[Case] = [
    Case("head_on", "expect", {"scenario": "straight"}, _protects(), "two vehicles, straight road"),
    Case("curve", "expect", {"scenario": "curve"}, _protects(), "head-on around a bend"),
    Case("parallel_50m", "expect", {"scenario": "parallel", "scenario_args": (("separation", 50.0),)}, _no_dip,
         "opposite directions on separate roads 50 m apart: must not dip"),
    Case("median_10m", "expect", {"scenario": "parallel", "scenario_args": (("separation", 10.0),)}, _protects(),
         "divided road, narrow median: glare crosses it, must dip"),
    Case("same_direction", "expect", {"scenario": "same_direction"}, _no_dip, "fast car follows a slow one: must not dip"),
    Case("overtake", "expect", {"scenario": "overtake"}, _protects(0.2), "overtake with an oncoming vehicle"),
    Case("accelerating", "expect", _ev("accelerate"), _protects(0.2), "oncoming vehicle accelerates 20 to 30 m/s"),
    Case("braking_oncoming", "expect", _ev("brake_stop"), _brake, "oncoming vehicle brakes to a stop"),
    Case("face_to_face_stop", "expect", _ev("face_to_face_stop"), _standoff, "both stop 120 m apart, facing"),
    Case("turn_off", "expect", {"scenario": "turnoff"}, _turnoff, "oncoming vehicle turns off at a junction"),
    Case("loss_50pct", "expect", {"scenario": "straight", "channel": ChannelConfig(loss_base=0.5)}, _loss, "50 % packet loss"),
    Case("dropout_after_dip", "expect", {"scenario": "straight", "channel": ChannelConfig(blackouts=((27.0, 50.0),))},
         _dropout_after, "link lost after the dip: fallback timer releases"),
    Case("dropout_before_dip", "limitation", {"scenario": "straight", "channel": ChannelConfig(blackouts=((10.0, 30.0),))},
         _dropout_before, "link down through the whole approach"),
    Case("spoof_phantom_car", "limitation", {"scenario": "solo", "spoofs": (Spoof("moving", 15.0, 40.0),)}, _spoof_moving,
         "attacker injects a consistent phantom oncoming car"),
    Case("spoof_phantom_static", "limitation", {"scenario": "solo", "spoofs": (Spoof("static", 15.0, 40.0),)}, _spoof_static,
         "attacker injects a phantom that never moves"),
    Case("spoof_replay", "expect", {"scenario": "straight", "spoofs": (Spoof("replay", 12.0, 14.0, x=300.0),)}, _replay,
         "old genuine packet replayed"),
    Case("flyover_map_only", "expect", _fly(), _map_removes_false_dip,
         "synthetic flyover over an opposite-direction road, 8 m apart in plan, map alone decides"),
    Case("flyover_no_map", "limitation", _fly(use_map=False), _geometry_false_dip,
         "same flyover, no map: geometry cannot see levels"),
    Case("divided_with_map", "expect", _fly(stacked=0.0, sensors=("baro", "aoa")), _protects(),
         "same layout, both roads on the ground, map and sensors available: must still dip"),
    Case("flyover_level_gate", "expect", _fly(sensors=("baro", "aoa")), _map_removes_false_dip,
         "flyover, map + barometer + antenna angle, barometer offset 0 (see the sweep for offset 1.5 m)"),
    Case("flyover_map_off_10m", "expect", _fly(map_offset_m=10.0, sensors=("baro", "aoa")), _map_removes_false_dip,
         "flyover, the module's map shifted 10 m (map error), map + sensors"),
    Case("map_wrong_tag_map_only", "limitation", _fly(stacked=0.0, says=1.0), _map_wrong_tag,
         "map wrongly says one carriageway is a flyover, map alone may gate: protection lost"),
    Case("map_wrong_tag_gated", "expect", _fly(stacked=0.0, says=1.0, sensors=("baro", "aoa"), sigma=1.5), _wrong_tag_gated,
         "same wrong tag, map + barometer + antenna angle must agree: the dip is kept, late"),
    Case("osm_flyover_real", "limitation", {"scenario": "osm_perungalathur", "use_map": True,
                                            "levels": LevelSensorConfig(baro=True, aoa=True, baro_offset_sigma_m=0.0)}, _osm_real,
         "real OSM geometry: Perungalathur flyover over a two-way road about 8 m away, with sensors"),
    Case("spoof_impossible_speed", "expect", {"scenario": "solo", "spoofs": (Spoof("fast", 15.0, 40.0),)}, _rejected,
         "packets claiming 150 m/s"),
]


def _one(name_system: Tuple[str, bool]) -> dict:
    name, system = name_system
    case = next(c for c in CASES if c.name == name)
    cfg = SimConfig(workdir="output", system=system, **case.cfg)
    tr = run(cfg)
    m = summarize(tr)
    m.pop("detail", None)
    m.pop("glare_by_victim_s", None)
    ev = [(v, e.t, e.kind, e.detail.get("how")) for v, evs in tr.events.items() for e in evs
          if e.kind in ("dip", "release", "override")]
    return {"name": name, "system": system, "m": m, "events": ev, "stats": dict(tr.stats)}


def run_suite(workers: int = 3) -> List[dict]:
    jobs = [(c.name, s) for c in CASES for s in (False, True)]
    with ProcessPoolExecutor(max_workers=workers) as ex:
        res = list(ex.map(_one, jobs))
    by = {(r["name"], r["system"]): r for r in res}
    out = []
    for c in CASES:
        r, b = by[(c.name, True)], by[(c.name, False)]
        ok, note = c.check(r, b)
        status = ("PASS" if ok else "FAIL") if c.kind == "expect" else ("LIMITATION (reproduced)" if ok else "CHANGED")
        out.append({"case": c.name, "kind": c.kind, "what": c.what, "status": status, "ok": ok, "note": note,
                    "glare_system_s": _g(r), "glare_baseline_s": _g(b), "early_releases": r["m"]["early_releases"],
                    "dips": r["m"]["overall_dips"], "unjustified_veto_s": r["m"]["veto_unjustified_s"]})
    return out


def print_suite(rows: List[dict]) -> None:
    print(f"\nScenario suite (simulation only; glare = victim-seconds within an assumed {G:.0f} m range [placeholder])")
    print(f"{'case':<24}{'status':<26}{'glare sys':>10}{'glare base':>11}{'dips':>6}{'early':>6}{'unjust s':>9}")
    for r in rows:
        print(f"{r['case']:<24}{r['status']:<26}{r['glare_system_s']:>10.1f}{r['glare_baseline_s']:>11.1f}"
              f"{r['dips']:>6}{r['early_releases']:>6}{r['unjustified_veto_s']:>9.1f}")
    print()
    for r in rows:
        print(f"  {r['case']}: {r['what']}\n      {r['note']}")


# ------------------------------------------------------------------ override sweep
SUSPENSIONS = (0.0, 10.0, 30.0, 60.0)
IMPATIENT_S = 1.0      # [P] STRESS CASE: override after 1 s on an unjustified veto (the longest such veto in traffic is ~1.7 s)


def _override_one(args) -> dict:
    seed, suspension, mode = args
    base = SimConfig(scenario="traffic", workdir="output", seed=seed)
    impatient = DriverConfig(mode="never", impatient_s=IMPATIENT_S)
    if mode == "baseline":
        cfg = replace(base, system=False)
    elif mode == "patient":                 # nobody ever overrides
        cfg = replace(base, params=replace(base.params, suspension_adaptive=False, suspension_s=suspension))
    elif mode == "fixed":                   # impatient drivers, fixed-clock suspension
        cfg = replace(base, params=replace(base.params, suspension_adaptive=False, suspension_s=suspension),
                      driver=impatient)
    else:                                   # 'adaptive': suspension ends with the overridden encounter (cap 60 s)
        cfg = replace(base, params=replace(base.params, suspension_adaptive=True), driver=impatient)
    m = summarize(run(cfg))
    return {"seed": seed, "suspension": suspension, "mode": mode, "glare": m["glare_by_range_s"][G],
            "from_overridden": m["glare_from_overridden_s"], "unjustified": m["veto_unjustified_s"],
            "overrides": m["overrides"], "early": m["early_releases"]}


def override_sweep(seeds: int = 8, workers: int = 3) -> List[dict]:
    jobs = []
    for sd in range(seeds):
        jobs.append((sd, 0.0, "baseline"))
        jobs.append((sd, 60.0, "patient"))
        jobs.append((sd, 60.0, "adaptive"))
        for s_ in SUSPENSIONS:
            jobs.append((sd, s_, "fixed"))
    with ProcessPoolExecutor(max_workers=workers) as ex:
        return list(ex.map(_override_one, jobs))


def override_table(rows: List[dict]) -> List[dict]:
    base = {r["seed"]: r["glare"] for r in rows if r["mode"] == "baseline"}
    out = []
    groups = [("patient", 60.0), ("adaptive", 60.0)] + [("fixed", s_) for s_ in SUSPENSIONS]
    for mode, s_ in groups:
        rs = [r for r in rows if r["mode"] == mode and r["suspension"] == s_]
        out.append({"mode": mode, "suspension": s_,
                    "glare": mean_ci([r["glare"] for r in rs]),
                    "reduction": mean_ci([1 - r["glare"] / base[r["seed"]] for r in rs if base[r["seed"]] > 0]),
                    "from_overridden": mean_ci([r["from_overridden"] for r in rs]),
                    "unjustified": mean_ci([r["unjustified"] for r in rs]),
                    "overrides": mean_ci([r["overrides"] for r in rs]),
                    "early": sum(r["early"] for r in rs)})
    return out


def print_override(tab: List[dict], rows: List[dict]) -> None:
    bg = mean_ci([r["glare"] for r in rows if r["mode"] == "baseline"])
    print(f"\nOverride-suspension sweep: traffic, 100 % equipped; no-system baseline glare {_fmt(bg, 0)} s (within {G:.0f} m, placeholder)")
    print("Impatient drivers press override after 1 s [P], a stress case, on a veto with nobody oncoming ahead. mean ±95% CI over seeds.")
    print(f"{'drivers':<10}{'suspend s':>10}{'glare s':>13}{'reduction':>12}{'overridden-src':>14}{'unjustified':>13}{'overrides':>11}{'early':>6}")
    print(f"{'':<10}{'':>10}{'':>13}{'':>12}{'glare 400m s':>14}{'veto s':>13}{'per run':>11}")
    for e in tab:
        print(f"{e['mode']:<10}{e['suspension']:>10.0f}{_fmt(e['glare'], 0):>13}{_fmt(e['reduction'], pct=True):>12}"
              f"{_fmt(e['from_overridden'], 0):>14}{_fmt(e['unjustified'], 0):>13}{_fmt(e['overrides'], 1):>11}{e['early']:>6}")


def watch(names: List[str], delay_ms: int = 150, hold_s: float = 3.0) -> None:
    """Show cases in sumo-gui, one after another (system on, seed 0, no baseline run, no pass/fail check)."""
    for n in names:
        case = next(c for c in CASES if c.name == n)
        print(f"\n[{n}] {case.kind}: {case.what}", flush=True)
        run(SimConfig(workdir="output", system=True, gui=True, gui_delay_ms=delay_ms, gui_hold_s=hold_s, **case.cfg))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--list", action="store_true", help="print the case names and exit")
    ap.add_argument("--gui", metavar="CASE", help="watch one case (or 'all') in sumo-gui instead of running the suite")
    ap.add_argument("--delay", type=int, default=150, help="GUI only: milliseconds per simulation step")
    ap.add_argument("--override-sweep", action="store_true")
    ap.add_argument("--seeds", type=int, default=8)
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--out", default="output/suite")
    a = ap.parse_args(argv)
    if a.list:
        for c in CASES:
            print(f"{c.name:<24}{c.kind:<12}{c.what}")
        return
    if a.gui:
        names = [c.name for c in CASES] if a.gui == "all" else [a.gui]
        unknown = [n for n in names if n not in {c.name for c in CASES}]
        if unknown:
            ap.error(f"unknown case {unknown[0]!r}; use --list")
        watch(names, a.delay)
        return
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    if a.override_sweep:
        rows = override_sweep(a.seeds, a.workers)
        tab = override_table(rows)
        with open(a.out + "_override.json", "w") as f:
            json.dump({"runs": rows, "table": tab}, f, indent=1, default=str)
        print_override(tab, rows)
    else:
        rows = run_suite(a.workers)
        with open(a.out + ".json", "w") as f:
            json.dump(rows, f, indent=1, default=str)
        print_suite(rows)


if __name__ == "__main__":
    main()
