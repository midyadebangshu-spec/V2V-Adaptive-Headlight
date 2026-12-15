"""Command line: python -m sim.run --scenario straight --compare --plot output/straight.png"""

import argparse
import json
import os
from dataclasses import replace

from analysis.metrics import summarize
from analysis.plots import plot_encounter
from sim.models import ChannelConfig, DriverConfig, SensorConfig
from sim.runner import SimConfig, run


def _fmt(v):
    return "-" if v is None else (f"{v:.2f}" if isinstance(v, float) else str(v))


def _print(name: str, m: dict) -> None:
    print(f"\n== {name} ==")
    for k in ("glare_exposure_s", "correct_dip_rate", "mean_dip_range_m", "mean_release_lag_s",
              "early_releases", "flicker_total", "veto_total_s", "veto_unjustified_s",
              "equipped_share", "packets_sent", "packets_delivered"):
        print(f"  {k:26s} {_fmt(m[k])}")
    sweep = "  ".join(f"{int(r)}m:{v:.1f}" for r, v in m["glare_by_range_s"].items())
    print(f"  glare vs assumed glare range (placeholder!)  {sweep}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--scenario", default="straight")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-system", action="store_true", help="baseline: nobody equipped")
    ap.add_argument("--compare", action="store_true", help="run baseline and system, print both")
    ap.add_argument("--penetration", type=float, default=1.0)
    ap.add_argument("--driver", default="never", choices=["never", "fixed", "normal"])
    ap.add_argument("--perfect-sensors", action="store_true")
    ap.add_argument("--loss", type=float, default=None, help="base packet loss probability")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--plot", default=None, help="PNG path (with --compare, '_system'/'_baseline' is inserted)")
    ap.add_argument("--json", default=None, help="write metrics as JSON")
    ap.add_argument("--workdir", default="output")
    a = ap.parse_args(argv)

    channel = ChannelConfig() if a.loss is None else ChannelConfig(loss_base=a.loss)
    base = SimConfig(scenario=a.scenario, seed=a.seed, penetration=a.penetration,
                     sensors=SensorConfig(perfect=a.perfect_sensors), channel=channel,
                     driver=DriverConfig(mode=a.driver), gui=a.gui, workdir=a.workdir)
    runs = [("system", True), ("baseline", False)] if a.compare else [("baseline" if a.no_system else "system", not a.no_system)]
    out = {}
    for name, system in runs:
        tr = run(replace(base, system=system))
        m = summarize(tr)
        _print(f"{a.scenario} / {name} / seed {a.seed}", m)
        out[name] = m
        if a.plot:
            root, ext = os.path.splitext(a.plot)
            path = f"{root}_{name}{ext}" if a.compare else a.plot
            os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
            plot_encounter(tr, path)
            print(f"  plot: {path}")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=2, default=str)
    return out


if __name__ == "__main__":
    main()
