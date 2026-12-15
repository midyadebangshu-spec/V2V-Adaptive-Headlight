"""Plots from a Trace. Matplotlib with the Agg backend (no display needed)."""

import math
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def plot_encounter(trace, path: str, title: str = "") -> None:
    """True distance between the two vehicles over time, with each vehicle's beam state underneath."""
    by = defaultdict(dict)
    for r in trace.rows:
        by[r.t][r.vid] = r
    ts = sorted(t for t in by if len(by[t]) >= 2)
    ids = sorted({r.vid for r in trace.rows})[:2]
    rng = [math.hypot(by[t][ids[0]].x - by[t][ids[1]].x, by[t][ids[0]].y - by[t][ids[1]].y) for t in ts]
    fig, ax = plt.subplots(figsize=(9, 4.2))
    ax.plot(ts, rng, color="#1a1a1a", lw=1.6, label="true distance")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("distance between vehicles (m)")
    top = max(rng) * 1.0
    for k, vid in enumerate(ids):
        y0 = -0.10 * top - k * 0.07 * top
        for t in ts:
            r = by[t][vid]
            ax.plot([t, t + trace.cfg.step_s], [y0, y0], lw=6, solid_capstyle="butt",
                    color="#3b78ff" if r.beam_high else "#ffb000")
        ax.text(ts[0], y0 - 0.025 * top, f"{vid}: blue = high beam, amber = low beam", fontsize=7, va="top")
    ax.axhline(0, color="#999", lw=0.5)
    ax.set_ylim(-0.32 * top, top * 1.02)
    ax.set_title(title or f"{trace.cfg.scenario}, system {'on' if trace.cfg.system else 'off'}, seed {trace.cfg.seed}")
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_penetration(rows, agg200, agg400, path: str) -> None:
    """Glare reduction against the share of equipped vehicles, with 95% CI and the p^2 reference.

    Two curves because the headline depends on the ASSUMED glare range (placeholder):
    the system dips at about 180 m, so a 400 m range counts glare it never tried to stop."""
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.4))
    ps = [e["penetration"] for e in agg200 if e["reduction"][0] is not None]
    for agg, colour, label in ((agg200, "#1f6feb", "assumed glare range 200 m"),
                               (agg400, "#9a6700", "assumed glare range 400 m")):
        pts = [(e["penetration"], 100 * e["reduction"][0], 100 * (e["reduction"][1] or 0.0))
               for e in agg if e["reduction"][0] is not None]
        ax[0].errorbar([p for p, _, _ in pts], [m for _, m, _ in pts], yerr=[h for _, _, h in pts],
                       marker="o", capsize=3, color=colour, label=label)
    xs = [i / 100 for i in range(0, 101)]
    ax[0].plot(xs, [100 * x * x for x in xs], "--", color="#888", label="p² (both vehicles must be equipped)")
    ax[0].plot(xs, [100 * x for x in xs], ":", color="#bbb", label="p (if equipping one vehicle were enough)")
    ax[0].set_xlabel("share of vehicles equipped (penetration)")
    ax[0].set_ylabel("glare reduction vs no system (%)")
    ax[0].set_title("Glare reduction needs both vehicles equipped")
    ax[0].set_ylim(-3, 103)
    ax[0].grid(alpha=0.25)
    ax[0].legend(fontsize=8, loc="upper left")

    pens = sorted({r["penetration"] for r in rows})
    for p in pens:
        v = [r["glare_200_s"] for r in rows if r["penetration"] == p]
        ax[1].scatter([p] * len(v), v, s=14, alpha=0.55, color="#1f6feb")
        ax[1].plot([p - 0.02, p + 0.02], [sum(v) / len(v)] * 2, color="#1a1a1a", lw=2)
    ax[1].set_xlabel("share of vehicles equipped (penetration)")
    ax[1].set_ylabel("victim-seconds of glare within 200 m (per run)")
    ax[1].set_title("Each dot is one seeded run; bar = mean")
    ax[1].grid(alpha=0.25)
    fig.suptitle("Penetration sweep: simulation only, placeholder glare model", fontsize=9, y=0.995)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
