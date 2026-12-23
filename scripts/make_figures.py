#!/usr/bin/env python3
"""Plots and tables for the report from results/paper/*.csv and
results/consensus_ablation/runs.csv.

  python3 scripts/make_figures.py            # writes results/paper/figures/*.png and tables.md
"""
import os as _os, sys as _sys  # put the repository root on the path
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import argparse
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

COLOURS = {"independent": "#888888", "centralized": "#d95f02", "centralized_clear": "#e6ab02",
           "kcf": "#7570b3", "decentralized": "#1b9e77"}
LABELS = {"independent": "Independent", "centralized": "Centralised", "centralized_clear": "Centralised (clear rule)",
          "kcf": "KCF", "decentralized": "Decentralised (ours)"}
ORDER = ["independent", "centralized", "centralized_clear", "kcf", "decentralized"]


def _ci(x: pd.Series) -> float:
    return 1.96 * x.std(ddof=1) / np.sqrt(len(x)) if len(x) > 1 else 0.0


def _read(d: str, name: str):
    p = os.path.join(d, f"{name}.csv")
    return pd.read_csv(p) if os.path.exists(p) else None


def sweep_plot(df, xlabel, metric, ylabel, path, numeric=True, title=None):
    fig, ax = plt.subplots(figsize=(5, 3.4))
    for s in ORDER:
        d = df[df.strategy == s]
        if d.empty:
            continue
        g = d.groupby("condition", sort=False)[metric]
        m, ci = g.mean(), g.apply(_ci)
        x = [float(c) for c in m.index] if numeric else range(len(m))
        ax.errorbar(x, m.values, yerr=ci.values, marker="o", ms=4, capsize=3, lw=1.5,
                    color=COLOURS[s], label=LABELS[s])
    if not numeric:
        ax.set_xticks(range(len(m)))
        ax.set_xticklabels(list(m.index))
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.text(0.01, 0.01, "bars: 95% CI of each mean (paired differences are in tables.md)", transform=ax.transAxes,
            fontsize=6, color="#555555", va="bottom")
    if title:
        ax.set_title(title, fontsize=10)
    ax.grid(alpha=0.3)
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


def paired_table(df, ref="decentralized", metric="rmse_mean"):
    """condition x strategy: mean, and paired difference from ``ref`` with 95% CI."""
    rows = []
    for cond, d in df.groupby("condition", sort=False):
        p = d.pivot(index="seed", columns="strategy", values=metric)
        row = {"condition": cond}
        for s in ORDER:
            if s not in p:
                continue
            row[LABELS[s]] = f"{p[s].mean():.2f}"
            if s != ref and ref in p:
                diff = (p[s] - p[ref]).dropna()
                ci = _ci(diff)
                row[f"{LABELS[s]} - ours"] = f"{diff.mean():+.2f} ± {ci:.2f}{'*' if abs(diff.mean()) > ci else ''}"
        rows.append(row)
    return pd.DataFrame(rows)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default="results/paper")
    ap.add_argument("--ablation", default="results/consensus_ablation/runs.csv")
    args = ap.parse_args()
    fig_dir = os.path.join(args.dir, "figures")
    os.makedirs(fig_dir, exist_ok=True)
    md = []

    # 1. error over time around a server crash
    ser = _read(args.dir, "series")
    if ser is not None:
        fig, ax = plt.subplots(figsize=(6, 3.4))
        for s in ORDER:
            d = ser[ser.strategy == s]
            piv = d.pivot(index="sec", columns="seed", values="mean")
            smooth = piv.rolling(10, center=True, min_periods=1).mean()
            m = smooth.mean(axis=1)
            ci = smooth.apply(_ci, axis=1)
            ax.plot(m.index, m.values, color=COLOURS[s], label=LABELS[s], lw=1.5)
            ax.fill_between(m.index, m - ci, m + ci, color=COLOURS[s], alpha=0.15, lw=0)
        ax.axvline(100, color="k", ls="--", lw=1)
        ax.text(101, 0.15, "server fails", fontsize=8, va="bottom")
        ax.set_xlabel("time (s)")
        ax.set_ylabel("team mean error (m)")
        ax.grid(alpha=0.3)
        ax.legend(frameon=False, fontsize=8, loc="upper right")
        fig.tight_layout()
        fig.savefig(os.path.join(fig_dir, "server_crash_series.png"), dpi=200)
        plt.close(fig)

    # 2-5. sweeps
    for name, xlabel, numeric in (("range", "communication range (m)", True),
                                  ("teamsize", "number of robots", True),
                                  ("loss", "packet-loss probability", True),
                                  ("carryspeed", "carry speed (m/s)", False)):
        df = _read(args.dir, name)
        if df is None:
            continue
        sweep_plot(df, xlabel, "rmse_mean", "RMSE (m)", os.path.join(fig_dir, f"{name}_rmse.png"), numeric)
        sweep_plot(df, xlabel, "reloc_err_mean", "error around moves (m)",
                   os.path.join(fig_dir, f"{name}_reloc.png"), numeric)
        md.append(f"### {name}: RMSE (m), paired difference from ours (* = significant)\n\n"
                  + paired_table(df).to_markdown(index=False) + "\n")
    ts = _read(args.dir, "teamsize")
    if ts is not None:
        ts = ts.assign(msgs_per_robot_per_s=ts.messages_sent / ts.condition.astype(float) / 300.0)
        sweep_plot(ts, "number of robots", "messages_sent", "messages sent per run",
                   os.path.join(fig_dir, "teamsize_messages.png"))
        sweep_plot(ts, "number of robots", "bytes_sent", "bytes sent per run",
                   os.path.join(fig_dir, "teamsize_bytes.png"))
        g = ts.groupby(["condition", "strategy"], sort=False)[["messages_sent", "bytes_sent"]].mean().round(0)
        md.append("### team size: communication cost per run (mean)\n\n" + g.reset_index().to_markdown(index=False) + "\n")

    # message-rate trade-off: error against messages
    rate = _read(args.dir, "rate")
    if rate is not None:
        fig, axes = plt.subplots(1, rate.condition.nunique(), figsize=(4.6 * rate.condition.nunique(), 3.4), squeeze=False)
        for ax, (cond, d) in zip(axes[0], rate.groupby("condition", sort=False)):
            g = d.groupby("strategy")[["messages_sent", "rmse_mean"]].mean()
            for s_name, row in g.iterrows():
                col = COLOURS.get(s_name, COLOURS["decentralized"])
                ax.scatter(row.messages_sent, row.rmse_mean, color=col, s=30,
                           marker="o" if s_name in COLOURS else "s")
                ax.annotate(s_name.replace("decentralized_p", "every ").replace("decentralized", "every step")
                            .replace("centralized", "centralised").replace("independent", "independent"),
                            (row.messages_sent, row.rmse_mean), fontsize=6, xytext=(3, 3), textcoords="offset points")
            ax.set_xlabel("messages sent per run")
            ax.set_ylabel("RMSE (m)")
            ax.set_title(cond, fontsize=9)
            ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(fig_dir, "rate_tradeoff.png"), dpi=200)
        plt.close(fig)
        g = rate.groupby(["condition", "strategy"], sort=False)[["rmse_mean", "messages_sent", "bytes_sent"]].mean().round(2)
        md.append("### broadcast rate: error against communication cost (means)\n\n"
                  + g.reset_index().to_markdown(index=False) + "\n")

    # 5b. gating sensitivity: false resets against missed (short) relocations
    gat = _read(args.dir, "gating")
    if gat is not None:
        g = gat[gat.strategy == "decentralized"].copy()
        g["gate_prob"] = g.condition.str.extract(r"p([0-9.]+)_")[0].astype(float)
        g["confirm"] = g.condition.str.extract(r"_c(\d+)")[0].astype(int)
        m = g.groupby(["confirm", "gate_prob"])[["rmse_mean", "gate_false_reset_rate", "gate_missed_small_rate",
                                                 "gate_false_outlier_rate"]].mean().reset_index()
        fig, ax = plt.subplots(1, 2, figsize=(9, 3.6))
        for c, d in m.groupby("confirm"):
            ax[0].plot(d.gate_prob, d.gate_false_reset_rate, "o-", label=f"false resets, confirm={c}")
            ax[0].plot(d.gate_prob, d.gate_missed_small_rate, "s--", label=f"missed short moves, confirm={c}")
            ax[1].plot(d.gate_prob, d.rmse_mean, "o-", label=f"confirm={c}")
        for a, yl in zip(ax, ("rate", "RMSE (m)")):
            a.set_xscale("logit")
            a.set_xlabel("gate probability (innovation gate)")
            a.set_ylabel(yl)
            a.legend(fontsize=7)
        fig.tight_layout()
        fig.savefig(os.path.join(fig_dir, "gating_tradeoff.png"), dpi=200)
        plt.close(fig)
        md.append("### gating sensitivity (decentralised; rates among scored gate decisions, means over 20 seeds)\n\n"
                  + m.round(3).to_markdown(index=False) + "\n")

    # 5c. adversarial: a compromised robot fabricates a relocation
    adv = _read(args.dir, "adversarial")
    if adv is not None:
        t = adv.groupby(["condition", "strategy"], sort=False).rmse_mean.mean().unstack().round(2)
        md.append("### adversarial: honest robots' RMSE (m) with one compromised robot (20 seeds)\n\n"
                  + t.reset_index().to_markdown(index=False) + "\n")
        rows = []
        for cond in [c for c in adv.condition.unique() if c.startswith("spoof")]:
            clean = "clean_" + cond.split("_")[1]
            for st in ("centralized", "decentralized_open", "decentralized"):
                a = adv[(adv.condition == cond) & (adv.strategy == st)].set_index("seed").rmse_mean
                b = adv[(adv.condition == clean) & (adv.strategy == st)].set_index("seed").rmse_mean
                x = a - b
                rows.append({"condition": cond, "strategy": st,
                             "attack - clean": f"{x.mean():+.2f} ± {_ci(x):.2f}" + ("*" if abs(x.mean()) > _ci(x) else "")})
        md.append("### adversarial: harm of the attack, paired with the same robots without it\n\n"
                  + pd.DataFrame(rows).to_markdown(index=False) + "\n")

    # 6. headline, los, multi-target tables
    for name in ("headline", "los", "multitarget"):
        df = _read(args.dir, name)
        if df is None:
            continue
        for metric in ("rmse_mean", "reloc_err_mean", "coordinator_failure_err_after"):
            if metric in df and df[metric].notna().any():
                md.append(f"### {name}: {metric}, paired difference from ours (* = significant)\n\n"
                          + paired_table(df, metric=metric).to_markdown(index=False) + "\n")

    # 7. calibration
    frames = [d for d in (_read(args.dir, n) for n in ("headline", "range", "teamsize")) if d is not None]
    frames = [f for f in frames]
    if frames:
        allr = pd.concat(frames)
        cal = allr.groupby("strategy")[["nees_mean", "nees_median", "nees_frac_in_95", "mix_cov_pred", "mix_cov_obs", "mix_ece", "mix_logscore"]].mean().reindex(ORDER).round(2)
        md.append("### calibration (consistent filter: median 1.39, mean 2, 95% share within 5.99)\n\n"
                  + cal.reset_index().to_markdown(index=False) + "\n")

    # 8. ablation table
    if os.path.exists(args.ablation):
        ab = pd.read_csv(args.ablation)
        piv = ab.groupby(["variant", "scenario"], sort=False)["rmse_mean"].mean().unstack().round(2)
        md.append("### ablation: RMSE (m) by scenario\n\n" + piv.reset_index().to_markdown(index=False) + "\n")

    with open(os.path.join(args.dir, "tables.md"), "w") as f:
        f.write("\n".join(md))
    print(f"wrote {fig_dir}/ and {os.path.join(args.dir, 'tables.md')}")


if __name__ == "__main__":
    main()
