"""Regenerate every data figure in the report (report/figures/).

Run from the repository root:

    python3 report/make_report_figures.py              # all figures
    python3 report/make_report_figures.py tradeoff     # one or more by name

Figures and their sources:

    sim_frame.png      Fig. 2  re-simulates seed 0 (sim/configs/default.yaml,
                               decentralised strategy) and draws the state at 20.1 s.
    tradeoff.pdf       Fig. 3  paired RMSE differences, read from
                               results/paper/{headline,range,loss}.csv and
                               results/robustness/runs.csv.
    query_example.pdf  Fig. 4  re-simulates seed 34 of the four-robot query study
                               (run_dispatch_comparison.py settings, default condition)
                               with nearest-route dispatch and with cooperative search.
    crash_series.pdf   (spare) team error over time around the server crash, from
                               results/paper/series.csv.

The CSV inputs are written by run_paper_experiments.py and run_consensus_ablation.py
(see the README). Fig. 1 is drawn in TikZ inside report/main.tex.
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Ellipse

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)                     # so that ``sim`` and the run scripts import
RES = os.path.join(ROOT, "results")
OUT = os.path.join(ROOT, "report", "figures")


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------
def paired(df, cond_col, cond, a, b, metric="rmse_mean", strat_col="strategy"):
    """Mean and 1.96*sd/sqrt(n) of (a - b), paired by seed."""
    d = df[df[cond_col] == cond].pivot_table(index="seed", columns=strat_col, values=metric)
    x = (d[a] - d[b]).dropna()
    return x.mean(), 1.96 * x.std(ddof=1) / np.sqrt(len(x))


def _ellipse(mean, cov, n_std=2.0, **kw):
    """Covariance ellipse spanning ``n_std`` standard deviations along each axis."""
    vals, vecs = np.linalg.eigh(np.asarray(cov, float))
    angle = np.degrees(np.arctan2(vecs[1, -1], vecs[0, -1]))
    w, h = 2 * n_std * np.sqrt(np.maximum(vals[::-1], 0.0))
    return Ellipse(mean, w, h, angle=angle, **kw)


# ---------------------------------------------------------------------------
# Fig. 2: one simulator frame
# ---------------------------------------------------------------------------
def sim_frame(seed=0, t_show=20.1):
    """Decentralised patrol at ``t_show`` s: robots, sensing range, links, target, beliefs."""
    from sim.harness import SimConfig, Simulation

    cfg = SimConfig.from_file(os.path.join(ROOT, "sim", "configs", "default.yaml")).with_overrides(
        strategy="decentralized", seed=seed)
    sim = Simulation(cfg)
    sim.run(time_limit=t_show - 0.05)          # the step loop stops at the first t >= limit

    colours = plt.rcParams["axes.prop_cycle"].by_key()["color"]
    env = sim.env
    fig, ax = plt.subplots(figsize=(7.75, 5.75))
    ax.imshow(env.grid, cmap="Greys", origin="lower", extent=(0, env.width, 0, env.height),
              interpolation="nearest", vmin=0, vmax=1.1, zorder=0)
    pos = {r.id: r.position for r in sim.robots}
    for i, j in sim.comm.graph.edges:          # communication links
        ax.plot([pos[i][0], pos[j][0]], [pos[i][1], pos[j][1]], color="tab:green", lw=1.5,
                alpha=0.75, zorder=2)
    for r in sim.robots:
        c = colours[r.id % len(colours)]
        ax.add_patch(Circle(r.position, r.sensor_range, fc=c, ec=c, alpha=0.09, lw=0.8, zorder=1))
        hx = r.position + 0.5 * np.array([np.cos(r.heading), np.sin(r.heading)])
        ax.plot([r.position[0], hx[0]], [r.position[1], hx[1]], color=c, lw=2, zorder=4)
        ax.plot(*r.position, "o", ms=12, color=c, mec="k", mew=1.5, zorder=5)
        ax.annotate(str(r.id), r.position, xytext=(8, 8), textcoords="offset points",
                    fontsize=11, color=c)
        b = r.beliefs.get(0)
        if b is not None and b.valid and b.cov is not None:
            ax.add_patch(_ellipse(b.mean, b.cov, fc="none", ec=c, lw=1.6, ls=":", zorder=4))
    for tg in sim.targets:
        ax.plot(*tg.position, marker="*", ms=22, color="gold", mec="k", mew=1.5, zorder=6)
    ax.set_xlim(0, env.width)
    ax.set_ylim(0, env.height)
    ax.set_aspect("equal")
    ax.set_xticks(range(0, int(env.width) + 1, 4))
    ax.set_title(f"Decentralised    |    {sim.t:.1f} s    |    {sim.comm.messages_sent()} messages",
                 fontsize=15)
    ax.set_xlabel("x (m)", fontsize=14)
    ax.set_ylabel("y (m)", fontsize=14)
    ax.tick_params(labelsize=13)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "sim_frame.png"), dpi=200)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Fig. 3: paired RMSE differences
# ---------------------------------------------------------------------------
def tradeoff():
    head = pd.read_csv(os.path.join(RES, "paper", "headline.csv"))
    rob = pd.read_csv(os.path.join(RES, "robustness", "runs.csv"))
    rng = pd.read_csv(os.path.join(RES, "paper", "range.csv"))
    loss = pd.read_csv(os.path.join(RES, "paper", "loss.csv"))
    c, d = "centralized", "decentralized"

    groups = [
        ("Failures", "#1f3b57", "o", [
            ("Normal", paired(head, "condition", "default", c, d)),
            ("Server crash", paired(head, "condition", "server_crash", c, d)),
            ("60 s outage", paired(rob, "scenario", "server_outage", c, "full", strat_col="variant")),
            ("2/5 robots fail", paired(rob, "scenario", "robot_crash", c, "full", strat_col="variant")),
        ]),
        ("Radio range", "#1b7a6e", "s", [
            (f"{r} m", paired(rng, "condition", r, c, d)) for r in sorted(rng.condition.unique())
        ]),
        ("Packet loss", "#a0522d", "D", [
            (f"{int(round(p * 100))}%", paired(loss, "condition", p, c, d))
            for p in sorted(loss.condition.unique())
        ]),
    ]

    fig, ax = plt.subplots(figsize=(3.4, 3.0))
    y, ticks, labels = 0, [], []
    for gi, (_, colour, marker, rows) in enumerate(groups):
        if gi:
            ax.axhline(y + 0.5, color="0.8", lw=0.6)
            y += 0.4
        for label, (m, ci) in rows:
            y += 1
            ax.errorbar(m, y, xerr=ci, fmt=marker, color=colour, ms=4, capsize=2, lw=1)
            ticks.append(y)
            labels.append(label)
    ax.axvline(0, color="k", lw=0.7)
    ax.set_yticks(ticks, labels, fontsize=7)
    ax.invert_yaxis()
    ax.tick_params(axis="x", labelsize=7)
    ax.set_xlabel("Centralised $-$ decentralised RMSE (m)", fontsize=7)
    ax.text(0.02, 1.01, "Centralised lower", transform=ax.transAxes, fontsize=6.5, weight="bold")
    ax.text(0.98, 1.01, "Decentralised lower", transform=ax.transAxes, fontsize=6.5,
            weight="bold", ha="right")
    ax.grid(axis="x", color="0.92", lw=0.5)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    fig.tight_layout(pad=0.2)
    fig.savefig(os.path.join(OUT, "tradeoff.pdf"), bbox_inches="tight", pad_inches=0.03)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Fig. 4: one query answered two ways
# ---------------------------------------------------------------------------
def _run_query(protocol, seed):
    """Run one four-robot query exactly as run_dispatch_comparison.py does, recording the
    path of every robot from the query until it closes, plus the estimates at the query."""
    import run_dispatch_comparison as rdc
    from sim.harness import SimConfig, Simulation

    strategy, extra = rdc.PROTOCOLS[protocol]
    cfg = SimConfig.from_file(os.path.join(ROOT, rdc.BASE)).with_overrides(
        strategy=strategy, seed=seed, **rdc.COMMON, **rdc.CONDITIONS["default"], **extra)
    sim = Simulation(cfg)
    t_query = rdc.COMMON["query_times"][0]
    paths = {r.id: [] for r in sim.robots}
    snap = {}

    def record(s):
        if s.t < t_query - 1e-9:
            return
        if not snap:                           # first step of the query
            snap["target"] = s.targets[0].position.copy()
            snap["estimates"] = {r.id: r.beliefs[0].mean.copy() for r in s.robots
                                 if 0 in r.beliefs and r.beliefs[0].valid}
        res = s.dispatcher.results[0] if s.dispatcher.results else None
        if res is None or not np.isfinite(res.t_end) or s.t <= res.t_end + 1e-9:
            for r in s.robots:
                paths[r.id].append(r.position.copy())

    sim.run(callback=record)
    res = sim.dispatcher.results[0]
    return sim, res, {k: np.array(v) for k, v in paths.items()}, snap


def query_example(seed=34):
    wall, floor = "#56636f", "#f8f9fb"
    c_r2, c_r0 = "#1f5c99", "#c4501b"
    panels = [("global", "Nearest route", [(2, c_r2)]),
              ("search", "Cooperative search", [(2, c_r2), (0, c_r0)])]

    fig, axes = plt.subplots(1, 2, figsize=(3.5, 1.9))
    for ax, (protocol, title, shown) in zip(axes, panels):
        sim, res, paths, snap = _run_query(protocol, seed)
        env = sim.env
        ax.imshow(np.where(env.grid > 0, 1.0, 0.0), origin="lower",
                  extent=(0, env.width, 0, env.height), interpolation="nearest",
                  cmap=matplotlib.colors.ListedColormap([floor, wall]), zorder=0)
        for rid, colour in shown:
            p = paths[rid]
            ax.plot(p[:, 0], p[:, 1], color=colour, lw=1.4, zorder=3)
            ax.plot(*p[0], "o", ms=4, mfc="white", mec=colour, mew=1.2, zorder=4)   # start
            ax.plot(*p[-1], "o", ms=3.5, color=colour, zorder=4)                    # end
        est = snap["estimates"][2]
        ax.plot(*est, "x", ms=5, mew=1.4, color="#1d2833", zorder=5)
        ax.plot(*snap["target"], "*", ms=8, color="#f4c430", mec="#1d2833", mew=0.6, zorder=5)
        ax.set_xlim(0, env.width)
        ax.set_ylim(0, env.height)
        ax.set_aspect("equal")
        ax.axis("off")
        ax.set_title(title, fontsize=7.5, weight="bold", color="#1d2833", pad=2)
        verb = "Reached in" if res.success else "Failed at"
        ax.text(0.5, -0.1, f"{verb} {res.t_end - res.t_start:.1f} s", transform=ax.transAxes,
                ha="center", va="top", fontsize=6.5, color="#1d2833")

    handles = [Line2D([], [], color=c_r2, lw=1.6, label="Robot 2"),
               Line2D([], [], color=c_r0, lw=1.6, label="Robot 0"),
               Line2D([], [], ls="", marker="x", color="#1d2833", mew=1.4, ms=5, label="Estimate"),
               Line2D([], [], ls="", marker="*", ms=8, color="#f4c430", mec="#1d2833",
                      mew=0.6, label="Target")]
    fig.legend(handles=handles, loc="lower center", ncol=4, frameon=False, fontsize=6.5,
               handlelength=1.4, columnspacing=1.0, bbox_to_anchor=(0.5, -0.02))
    fig.subplots_adjust(left=0.01, right=0.99, top=0.9, bottom=0.2, wspace=0.06)
    fig.savefig(os.path.join(OUT, "query_example.pdf"), bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)


# ---------------------------------------------------------------------------
# spare: error over time around the server crash (not in the final paper)
# ---------------------------------------------------------------------------
def crash_series():
    s = pd.read_csv(os.path.join(RES, "paper", "series.csv"))
    styles = [("independent", "Independent", "#888888", ":"),
              ("centralized", "Centralised", "#1f3b57", "-"),
              ("decentralized", "Decentralised (ours)", "#c0392b", "-")]
    fig, ax = plt.subplots(figsize=(3.4, 1.7))
    for key, label, colour, ls in styles:
        d = s[s.strategy == key].pivot_table(index="sec", columns="seed", values="mean")
        d = d.rolling(10, min_periods=1).mean()          # 10 s moving average per seed
        m = d.mean(axis=1)
        ci = 1.96 * d.std(axis=1, ddof=1) / np.sqrt(d.shape[1])
        ax.plot(m.index, m, color=colour, ls=ls, lw=1.1, label=label)
        ax.fill_between(m.index, m - ci, m + ci, color=colour, alpha=0.15, lw=0)
    ax.axvline(100, color="k", lw=0.7, ls="--")
    ax.text(102, ax.get_ylim()[1] * 0.97, "server fails", fontsize=6.5, va="top")
    ax.set_xlabel("Time (s)", fontsize=7)
    ax.set_ylabel("Mean error (m)", fontsize=7)
    ax.tick_params(labelsize=7)
    ax.set_xlim(0, s.sec.max())
    ax.legend(fontsize=6.5, frameon=False, loc="upper right", ncol=3,
              bbox_to_anchor=(1.0, 1.18))
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    fig.tight_layout(pad=0.3)
    fig.savefig(os.path.join(OUT, "crash_series.pdf"))
    plt.close(fig)


FIGURES = {"sim_frame": sim_frame, "tradeoff": tradeoff, "query_example": query_example,
           "crash_series": crash_series}

if __name__ == "__main__":
    names = sys.argv[1:] or list(FIGURES)
    unknown = [n for n in names if n not in FIGURES]
    if unknown:
        sys.exit(f"unknown figure(s): {', '.join(unknown)}; choose from {', '.join(FIGURES)}")
    os.makedirs(OUT, exist_ok=True)
    for n in names:
        FIGURES[n]()
        print("wrote", n)
