"""Level-gate sweep: how much barometer and antenna-angle error does the combined rule tolerate?

Two layouts, same geometry (a flyover over an opposite-direction road 8 m away in plan):
  * TRUE flyover, map correct:        success = no dip (a false dip removed)
  * divided road, map WRONG (tagged flyover): success = at least one dip (protection kept); a run with no dip is a
    MISSED dip, the harmful error.
For each sensor set and error level, over `seeds` seeds. Every sensor number is a placeholder [P]; the sweep asks
"how much error can the rule tolerate", it does not show that real hardware achieves it. Simulation only.

    python -m sim.levelsweep --seeds 20 --workers 3 --out output/level_sweep.json
"""

import argparse
import json
import math
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from typing import Dict, List

from sim.models import LevelSensorConfig
from sim.runner import SimConfig, run
from v2v.params import Params

SENSOR_SETS = {"map only": None, "map + baro": ("baro",), "map + angle": ("aoa",), "map + baro + angle": ("baro", "aoa")}
OFFSET_SIGMAS = (0.5, 1.5, 3.0)       # [P] barometer per-unit offset, 1 sigma, metres
LAYOUTS = {"flyover": dict(stacked=1.0, says=-1.0), "wrong_tag": dict(stacked=0.0, says=1.0)}


def _cfg(sensors, sigma, layout, seed, bad_fraction=0.0, workdir="output") -> SimConfig:
    lay = LAYOUTS[layout]
    args = (("separation", 8.0), ("stacked", lay["stacked"]), ("map_says_stacked", lay["says"]))
    if sensors is None:
        return SimConfig(scenario="flyover", scenario_args=args, use_map=True, seed=seed, workdir=workdir,
                         params=Params(level_require_physical=False))
    lv = LevelSensorConfig(baro="baro" in sensors, aoa="aoa" in sensors, baro_offset_sigma_m=sigma,
                           baro_bad_fraction=bad_fraction)
    return SimConfig(scenario="flyover", scenario_args=args, use_map=True, seed=seed, workdir=workdir, levels=lv)


def _one(job) -> dict:
    name, sigma, layout, seed, bad = job
    tr = run(_cfg(SENSOR_SETS[name], sigma, layout, seed, bad))
    dips = sum(1 for es in tr.events.values() for e in es if e.kind == "dip")
    return {"set": name, "sigma": sigma, "layout": layout, "seed": seed, "bad": bad, "dips": dips}


def wilson(k: int, n: int, z: float = 1.96):
    """95 % Wilson interval for a proportion."""
    if n == 0:
        return (0.0, 1.0)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def sweep(seeds: int = 20, workers: int = 3, bad: float = 0.0) -> List[dict]:
    jobs = []
    for name in SENSOR_SETS:
        sigmas = (OFFSET_SIGMAS[1],) if SENSOR_SETS[name] is None or "baro" not in SENSOR_SETS[name] else OFFSET_SIGMAS
        for sg in sigmas:
            for layout in LAYOUTS:
                for s in range(seeds):
                    jobs.append((name, sg, layout, s, bad))
    with ProcessPoolExecutor(max_workers=workers) as ex:
        return list(ex.map(_one, jobs))


def table(rows: List[dict]) -> List[dict]:
    keys = sorted({(r["set"], r["sigma"]) for r in rows}, key=lambda k: (list(SENSOR_SETS).index(k[0]), k[1]))
    out = []
    for name, sg in keys:
        fl = [r for r in rows if r["set"] == name and r["sigma"] == sg and r["layout"] == "flyover"]
        wt = [r for r in rows if r["set"] == name and r["sigma"] == sg and r["layout"] == "wrong_tag"]
        removed = sum(1 for r in fl if r["dips"] == 0)
        missed = sum(1 for r in wt if r["dips"] == 0)
        out.append({"set": name, "offset_sigma_m": sg if SENSOR_SETS[name] and "baro" in SENSOR_SETS[name] else None,
                    "runs": len(fl), "false_dip_removed": removed / len(fl) if fl else None,
                    "false_dip_removed_ci": wilson(removed, len(fl)),
                    "missed_dip": missed / len(wt) if wt else None, "missed_dip_ci": wilson(missed, len(wt))})
    return out


def print_table(tab: List[dict], bad: float = 0.0) -> None:
    print(f"\nLevel gate sweep (simulation only, placeholder sensor errors [P]; {100 * bad:.0f} % of barometers faulty)")
    print(f"{'sensors':<22}{'offset sd':>10}{'runs':>6}  {'false dip removed':>22}  {'dip MISSED (wrong tag)':>26}")
    for t in tab:
        sg = "-" if t["offset_sigma_m"] is None else f"{t['offset_sigma_m']:.1f} m"
        a, b = t["false_dip_removed_ci"], t["missed_dip_ci"]
        print(f"{t['set']:<22}{sg:>10}{t['runs']:>6}  {100 * t['false_dip_removed']:>8.0f} % [{100 * a[0]:.0f}-{100 * a[1]:.0f}]"
              f"{100 * t['missed_dip']:>14.0f} % [{100 * b[0]:.0f}-{100 * b[1]:.0f}]")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--bad", type=float, default=0.0, help="share of barometers that are faulty (+10 m)")
    ap.add_argument("--out", default="output/level_sweep.json")
    a = ap.parse_args(argv)
    rows = sweep(a.seeds, a.workers, a.bad)
    tab = table(rows)
    import os
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    with open(a.out, "w") as f:
        json.dump({"runs": rows, "table": tab, "bad_fraction": a.bad}, f, indent=1)
    print_table(tab, a.bad)


if __name__ == "__main__":
    main()
