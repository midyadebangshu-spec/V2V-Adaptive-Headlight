"""Batch runs: penetration sweep with paired baselines and 95% confidence intervals.

    python -m sim.sweep --scenario traffic --seeds 10 --workers 3 --out output/penetration

For every seed the traffic is identical whatever the beams do, so each
penetration level is compared against the SAME seed's no-system baseline
(paired). Equipment is nested: a vehicle equipped at penetration p is also
equipped at any higher penetration.
"""

import argparse
import json
import math
import os
import statistics
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from typing import Dict, List, Optional, Sequence

from analysis.metrics import summarize
from analysis.plots import plot_penetration
from sim.runner import SimConfig, run

# Two-sided 95% Student-t critical values, df = 1..30.
_T95 = [12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179, 2.160,
        2.145, 2.131, 2.120, 2.110, 2.101, 2.093, 2.086, 2.080, 2.074, 2.069, 2.064, 2.060, 2.056,
        2.052, 2.048, 2.045, 2.042]


def mean_ci(xs: Sequence[float]):
    """(mean, half-width of the 95% CI); half-width is None for fewer than two samples."""
    xs = [x for x in xs if x is not None]
    if not xs:
        return None, None
    m = statistics.fmean(xs)
    if len(xs) < 2:
        return m, None
    t = _T95[len(xs) - 2] if len(xs) - 1 <= 30 else 1.96
    return m, t * statistics.stdev(xs) / math.sqrt(len(xs))


def _one(cfg: SimConfig) -> dict:
    m = summarize(run(cfg))
    return {
        "penetration": cfg.penetration if cfg.system else 0.0,
        "seed": cfg.seed,
        "glare_400_s": m["glare_by_range_s"][400.0],
        "glare_200_s": m["glare_by_range_s"][200.0],
        "glare_by_range_s": m["glare_by_range_s"],
        "encounters": m["encounters"],
        "by_equipment": m["encounters_by_equipment"],
        "correct_dip_rate": m["correct_dip_rate"],
        "early_releases": m["early_releases"],
        "mean_dip_range_m": m["mean_dip_range_m"],
        "mean_release_lag_s": m["mean_release_lag_s"],
        "veto_total_s": m["veto_total_s"],
        "veto_unjustified_s": m["veto_unjustified_s"],
        "flicker_total": m["flicker_total"],
        "equipped_share": m["equipped_share"],
        "vehicles": m["vehicles"],
    }


def penetration_sweep(base: SimConfig, penetrations: Sequence[float], seeds: Sequence[int],
                      workers: int = 3) -> List[dict]:
    jobs = []
    for sd in seeds:
        jobs.append(replace(base, seed=sd, system=False))
        for p in penetrations:
            jobs.append(replace(base, seed=sd, system=True, penetration=p))
    if workers <= 1:
        return [_one(j) for j in jobs]
    with ProcessPoolExecutor(max_workers=workers) as ex:
        return list(ex.map(_one, jobs))


def aggregate(rows: List[dict], glare_key: str = "glare_200_s") -> List[dict]:
    """Per penetration: paired glare reduction vs the same seed's baseline, with 95% CI."""
    base = {r["seed"]: r for r in rows if r["penetration"] == 0.0}
    out = []
    for p in sorted({r["penetration"] for r in rows}):
        rs = [r for r in rows if r["penetration"] == p]
        red = [1.0 - r[glare_key] / base[r["seed"]][glare_key]
               for r in rs if base[r["seed"]][glare_key] > 0]
        both = [r["by_equipment"]["both"]["encounters"] / r["encounters"] for r in rs if r["encounters"]]
        entry = {"penetration": p, "n": len(rs),
                 "glare_s": mean_ci([r[glare_key] for r in rs]),
                 "reduction": mean_ci(red),
                 "share_both_equipped": mean_ci(both),
                 "correct_dip_rate": mean_ci([r["correct_dip_rate"] for r in rs]),
                 "early_releases_total": sum(r["early_releases"] for r in rs),
                 "veto_unjustified_s": mean_ci([r["veto_unjustified_s"] for r in rs]),
                 "mean_release_lag_s": mean_ci([r["mean_release_lag_s"] for r in rs]),
                 "mean_dip_range_m": mean_ci([r["mean_dip_range_m"] for r in rs])}
        out.append(entry)
    return out


def _fmt(pair, nd=2, pct=False):
    m, h = pair
    if m is None:
        return "-"
    f = (lambda v: f"{100 * v:.0f}%") if pct else (lambda v: f"{v:.{nd}f}")
    return f(m) if h is None else f"{f(m)} ±{f(h)}"


def print_table(agg: List[dict], glare_label: str) -> None:
    print(f"\nPenetration sweep ({glare_label}); mean ±95% CI over seeds, glare reduction paired with same-seed baseline")
    print(f"{'pen':>5} {'n':>3} {'glare s':>14} {'reduction':>12} {'both equipped':>14} {'p^2':>6} "
          f"{'correct dip':>12} {'early':>6} {'unjust veto s':>14}")
    for e in agg:
        print(f"{e['penetration']:>5.2f} {e['n']:>3} {_fmt(e['glare_s'], 0):>14} {_fmt(e['reduction'], pct=True):>12} "
              f"{_fmt(e['share_both_equipped'], pct=True):>14} {100 * e['penetration'] ** 2:>5.0f}% "
              f"{_fmt(e['correct_dip_rate'], pct=True):>12} {e['early_releases_total']:>6} {_fmt(e['veto_unjustified_s'], 0):>14}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--scenario", default="traffic")
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--penetrations", type=float, nargs="+", default=[0.1, 0.25, 0.5, 0.75, 1.0])
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--out", default="output/penetration")
    ap.add_argument("--workdir", default="output")
    a = ap.parse_args(argv)

    base = SimConfig(scenario=a.scenario, workdir=a.workdir)
    rows = penetration_sweep(base, a.penetrations, list(range(a.seeds)), a.workers)
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    with open(a.out + ".json", "w") as f:
        json.dump(rows, f, indent=1, default=str)
    for key, label in (("glare_200_s", "glare within an assumed 200 m glare range [placeholder]"),
                       ("glare_400_s", "glare within an assumed 400 m glare range [placeholder]")):
        print_table(aggregate(rows, key), label)
    plot_penetration(rows, aggregate(rows, "glare_200_s"), aggregate(rows, "glare_400_s"), a.out + ".png")
    print(f"\nwrote {a.out}.json and {a.out}.png")
    return rows


if __name__ == "__main__":
    main()
