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
