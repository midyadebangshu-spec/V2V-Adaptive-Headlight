"""Regenerate RESULTS.md from the saved result files in results/data/.

    python -m analysis.make_results

Every number in the tables comes from the JSON files written by `python -m sim.sweep` and
`python -m sim.suite` (copy them from output/ to results/data/ after a run). Nothing is typed in by hand
except the explanatory text.
"""

import json
import os
import subprocess
from dataclasses import asdict

from sim.sweep import aggregate, mean_ci
from sim.suite import override_table, G
from v2v.params import Params

DATA = "results/data"


def ci(pair, nd=0, pct=False):
    m, h = pair
    if m is None:
        return "n/a"
    f = (lambda v: f"{100 * v:.0f} %") if pct else (lambda v: f"{v:.{nd}f}")
    return f(m) if h is None else f"{f(m)} ±{f(h)}".replace("%  ±", "% ±")


def _commit() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], text=True).strip()
    except Exception:
        return "unknown"


def penetration_section(rows) -> str:
    a200, a400 = aggregate(rows, "glare_200_s"), aggregate(rows, "glare_400_s")
    seeds = len({r["seed"] for r in rows})
    early = sum(r["early_releases"] for r in rows)
    lines = [f"**{len(rows)} runs** ({seeds} seeded traffic patterns x baseline plus {len(a200) - 1} penetration levels), "
             f"{rows[0]['vehicles']} vehicles per run, mean with 95 % confidence interval across seeds. "
             "Each run is compared with the no-system run of the same seed (paired).", "",
             "| Equipped share | Encounters with both vehicles equipped | Glare reduction, assumed 200 m range | "
             "Glare reduction, assumed 400 m range | p² |", "|---|---|---|---|---|"]
    for e200, e400 in zip(a200, a400):
        if e200["penetration"] == 0.0:
            continue
        p = e200["penetration"]
        lines.append(f"| {100 * p:.0f} % | {ci(e200['share_both_equipped'], pct=True)} | {ci(e200['reduction'], pct=True)} | "
                     f"{ci(e400['reduction'], pct=True)} | {100 * p * p:.0f} % |")
    base = next(e for e in a200 if e["penetration"] == 0.0)
    full = a200[-1]
    lines += ["",
              f"Without the system, a run has {ci(base['glare_s'])} victim-seconds of glare within 200 m "
              f"(mean ±95 % CI); with everyone equipped, {ci(full['glare_s'])}.",
              "", f"Early releases (beam restored before the other vehicle had passed): **{early}** in {len(rows)} runs. "
              f"Unjustified low-beam time at full equipment: {ci(full['veto_unjustified_s'])} s per run "
              "(the visibility cost, mostly the release delay after each pass).",
              "", "![penetration sweep](results/penetration.png)"]
    return "\n".join(lines)


def suite_section(rows) -> str:
    lines = ["Each case is run with the system and with nobody equipped on the same seed. "
             "'PASS' = the design's promise held. 'LIMITATION' = a known failure that still reproduces "
             "(the check fails if the behaviour changes, so a limitation cannot quietly disappear).", "",
             f"| Case | What happens | Result | Glare, system (s) | Glare, no system (s) | Early releases |",
             "|---|---|---|---|---|---|"]
    for r in rows:
        status = "PASS" if r["status"] == "PASS" else ("LIMITATION" if r["status"].startswith("LIMITATION") else r["status"])
        lines.append(f"| {r['case']} | {r['what']} | **{status}** | {r['glare_system_s']:.1f} | "
                     f"{r['glare_baseline_s']:.1f} | {r['early_releases']} |")
    lines += ["", f"Glare = victim-seconds within an assumed {G:.0f} m range (placeholder).", "", "Notes per case:", ""]
    for r in rows:
        lines.append(f"- **{r['case']}**: {r['note']}.")
    npass = sum(r["status"] == "PASS" for r in rows)
    nlim = sum(r["status"].startswith("LIMITATION") for r in rows)
    lines += ["", f"**{npass} of {len(rows)} cases pass, {nlim} known limitations reproduce, "
                  f"{sum(r['early_releases'] for r in rows)} early releases.**",
              "", "![head-on, system on](results/straight_system.png)", "",
              "![head-on, no system](results/straight_baseline.png)"]
    return "\n".join(lines)


def override_section(d) -> str:
    tab = override_table(d["runs"])
    seeds = len({r["seed"] for r in d["runs"]})
    base = mean_ci([r["glare"] for r in d["runs"] if r["mode"] == "baseline"])
    names = {("patient", 60.0): "Never override", ("adaptive", 60.0): "Impatient, **adaptive** (floor 5 s, cap 60 s)"}
    lines = [f"Traffic scenario, everyone equipped, {seeds} seeds. No-system glare: {ci(base)} s. "
             "The driver is a **stress case**: they press the override after about 1 s on a veto with nobody oncoming "
             "within 400 m. This is an invented behaviour, not a measured one.", "",
             "| Drivers | Suspension | Glare (s) | Glare reduction | Unjustified low beam (s) | Overrides per run |",
             "|---|---|---|---|---|---|"]
    for e in tab:
        who = names.get((e["mode"], e["suspension"]), "Impatient")
        sus = "n/a" if e["mode"] == "patient" else ("calculated" if e["mode"] == "adaptive" else f"fixed {e['suspension']:.0f} s")
        lines.append(f"| {who} | {sus} | {ci(e['glare'])} | {ci(e['reduction'], pct=True)} | "
                     f"{ci(e['unjustified'])} | {ci(e['overrides'], 0)} |")
    lines += ["", "A fixed long suspension is costly because the system is off when the next vehicle arrives. The calculated "
              "suspension keeps most of the benefit but is **not statistically distinguishable from a fixed 10 s** here "
              "(confidence intervals overlap). All overrides in this sweep happen with nobody oncoming, so the main purpose "
              "of the calculated rule, staying off through the one overridden encounter, is covered only by unit tests."]
    return "\n".join(lines)


def level_section(d, dbad) -> str:
    def block(dd, title):
        lines = [f"**{title}**", "", "| Sensors | Barometer offset sd | Runs | False dip removed (true flyover) | Dip MISSED (wrong layer tag) |",
                 "|---|---|---|---|---|"]
        for t in dd["table"]:
            sg = "-" if t["offset_sigma_m"] is None else f"{t['offset_sigma_m']:.1f} m"
            a, b = t["false_dip_removed_ci"], t["missed_dip_ci"]
            lines.append(f"| {t['set']} | {sg} | {t['runs']} | {100 * t['false_dip_removed']:.0f} % ({100 * a[0]:.0f}-{100 * a[1]:.0f}) | "
                         f"{100 * t['missed_dip']:.0f} % ({100 * b[0]:.0f}-{100 * b[1]:.0f}) |")
        return "\n".join(lines)
    return (block(d, "All barometers healthy") + "\n\n" + block(dbad, "30 % of barometers faulty (+10 m)") + "\n\n"
            "Percentages are shares of 20 seeded runs, with 95 % Wilson intervals in brackets; with 20 runs an observed 0 % "
            "only rules out rates above about 16 %.")


def params_section() -> str:
    p = Params()
    keep = ["t_dip", "d_min", "radio_range", "n_confirm", "theta_onc", "lat_max", "v_close_min", "v_min", "gap_needed",
            "allowance_floor", "irrelevant_hold", "packet_timeout", "max_extrapolate", "suspension_floor_s", "suspension_s"]
    d = asdict(p)
    return "| Parameter | Value |\n|---|---|\n" + "\n".join(f"| `{k}` | {d[k]:.4g} |" for k in keep)


TEMPLATE = """# Results

> **Simulation results, not road results.** Everything below comes from a SUMO traffic simulation with our own V2V and beam logic.
> Real GPS, radio and optics behaviour has not been tested. The glare numbers use a **geometric proxy with placeholder numbers**
> (beam half-angle 10 degrees, an assumed glare range); they are not photometric. Every tunable value is a placeholder ([P]) until tuned.
> Generated by `python -m analysis.make_results` from the data in `results/data/` at commit `{commit}`.

## How to read these numbers

- **Glare** = victim-seconds: one driver, inside another vehicle's high-beam cone, facing it, within the assumed glare range, for one
  second. The headline depends directly on the assumed range, so results are shown at 200 m and 400 m. Quote both with the assumption,
  never one number alone. A cited glare range is an open item.
- **Both vehicles must be equipped.** An equipped vehicle only learns about other equipped vehicles, so glare reduction grows about like
  the square of the equipped share, not linearly. A single-penetration number without this statement is misleading.
- **Baseline.** The no-system driver here never dips (worst case). Real drivers dip some of the time, and no source for that is
  cited yet, so the baseline flatters the system. Treat reductions as upper bounds.
- **Early release** (beam restored before the other vehicle passed) is the harmful error; it is checked against simulator truth with a
  hand-built test that must flag one.

## 1. Penetration sweep

{penetration}

Reading: half the fleet equipped removes only about a quarter of the glare. Equipping one vehicle does not protect the other driver.
The roadmap options are a mandate (the ABS analogy) or a camera fallback for unequipped vehicles; neither is simulated.

## 2. Scenario suite

{suite}

## 3. Override suspension sweep

{override}

## 4. Level gate sweep (flyover over road)

Does the combined map + barometer + antenna-angle rule remove false dips at flyovers without removing real ones? Layout: a flyover over an opposite-direction road, 8 m apart in plan. In the **true flyover** runs the map is right and success is *no dip*. In the **wrong layer tag** runs the road is really a divided carriageway but the map says flyover, and a *missing* dip is the harmful error. "Map only" is the old behaviour. **Every sensor error is a placeholder [P]**; the table shows how much error the rule tolerates, not what real hardware achieves, and no radio propagation is modelled.

{level}

Reading: the map alone removes every false dip but also loses protection every time the tag is wrong. A barometer confirms most flyovers, but a per-unit offset of a few metres and faulty units let wrong tags through (15 % at 1.5 m offset, 55 % at 3 m). Adding the antenna angle as a veto brought the missed-dip rate to 0 of 20 in every configuration, including 30 % faulty barometers, at the cost of confirming fewer true flyovers (50 to 65 %), because a noisy angle often says "level". The antenna angle alone never confirms a flyover. The angle also only works inside 150 m, so when it overturns a wrong map the dip comes late: about 124 m instead of 200 m in the one seed measured (suite case `map_wrong_tag_gated`: 3.6 s of glare against 8.6 s with no system, still above the 100 m the metric requires).

## 5. Parameters used

All values are placeholders [P] (the radio range and timing figures are untuned assumptions):

{params}

## 6. Known limitations of these results

- Simulation only; the sensor, channel and driver models are simple (correlated GPS noise, distance-based packet loss, fixed latency).
- Map errors are tested on one synthetic flyover layout and one real OSM flyover, not across the real extracts; the barometer and antenna-angle errors are placeholders with no radio propagation model.
- The standoff fix needs a held heading or a compass on real hardware, since GPS course is unreliable at a standstill.
- Spoofing: a kinematically consistent fake car forces a dip (visibility cost, never glare); signed messages are future work.
- No hill-crest, swerve or fog/rain scenarios. Straight-road noise tests used independent Gaussian noise; real GPS error is correlated.
- The traffic scenario is one synthetic two-way road with 24 vehicles; it is not a measured Indian highway.

## 7. Reproduce

```bash
./.venv/bin/python -m sim.sweep --seeds 10 --workers 3 --out output/penetration      # about 10 minutes
./.venv/bin/python -m sim.suite                                                       # about 20 seconds
./.venv/bin/python -m sim.suite --override-sweep --seeds 8 --workers 3               # about 20 minutes
./.venv/bin/python -m sim.levelsweep --seeds 20 --out output/level_sweep.json              # about 3 minutes
./.venv/bin/python -m sim.levelsweep --seeds 20 --bad 0.3 --out output/level_sweep_bad.json
./.venv/bin/python -m sim.run --scenario straight --compare --plot results/straight.png
cp output/penetration.json output/suite.json output/suite_override.json output/level_sweep.json output/level_sweep_bad.json results/data/
./.venv/bin/python -m analysis.make_results
```
"""


def main():
    pen = json.load(open(f"{DATA}/penetration.json"))
    suite = json.load(open(f"{DATA}/suite.json"))
    ovr = json.load(open(f"{DATA}/suite_override.json"))
    lev, levbad = json.load(open(f"{DATA}/level_sweep.json")), json.load(open(f"{DATA}/level_sweep_bad.json"))
    text = TEMPLATE.format(commit=_commit(), penetration=penetration_section(pen), suite=suite_section(suite),
                           override=override_section(ovr), params=params_section(), level=level_section(lev, levbad))
    with open("RESULTS.md", "w") as f:
        f.write(text)
    print("wrote RESULTS.md")


if __name__ == "__main__":
    main()
