"""Recompute dispatch statistics and publication exports from saved CSV files."""
import os as _os, sys as _sys  # put the repository root on the path
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import argparse
import json
import hashlib
import zipfile
import shutil
from importlib.metadata import version
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.patches import Ellipse

from sim.dispatch_analysis import analyse_study
from sim.environment import Environment
from sim.planning import plan_path
from sim.dispatch_experiments import experiment_manifest
from sim.harness import SimConfig


def export_paper_results(folder, paper_dir):
    """Publish a small evidence set beside the team's existing paper outputs."""
    folder, paper_dir = Path(folder), Path(paper_dir)
    summary = pd.read_csv(folder / "evaluation_summary.csv")
    paired = pd.read_csv(folder / "paired_differences.csv")
    keys = ["condition", "architecture", "variant"]
    effects = paired[paired.metric == "success_by_deadline"][keys +
                     ["difference", "low", "high", "improvements", "harms"]].rename(columns={
                         "difference": "paired_success_difference", "low": "paired_success_low",
                         "high": "paired_success_high"})
    evidence = summary.merge(effects, on=keys, how="left", validate="one_to_one")
    protocol = json.loads((folder / "protocol.json").read_text())
    evidence["protocol_version"] = protocol["protocol_version"]
    evidence["confidence_threshold"] = protocol["confidence_threshold"]
    paper_dir.mkdir(parents=True, exist_ok=True)
    (paper_dir / "figures").mkdir(exist_ok=True)
    evidence.to_csv(paper_dir / "dispatch_summary.csv", index=False)
    for name in ("policy_activity", "changed_choice_example"):
        source = folder / "figures" / f"{name}.png"
        if source.exists():
            shutil.copy2(source, paper_dir / "figures" / f"dispatch_{name}.png")
    print(f"Published dispatch summary and selected figures to {paper_dir}")


def make_figures(folder):
    folder = Path(folder)
    summary, paired = analyse_study(folder)
    figures = folder / "figures"
    figures.mkdir(exist_ok=True)
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False})
    colours = {"nearest": "#666666", "covariance": "#0072B2", "mixture": "#D55E00"}
    def save(fig, name):
        fig.tight_layout()
        fig.savefig(figures / f"{name}.png", dpi=240)
        fig.savefig(figures / f"{name}.pdf")
        plt.close(fig)
    groups = list(summary.groupby(["condition", "architecture"], sort=True))
    labels = [f"{c}\n{a}" for (c, a), _ in groups]
    fig, ax = plt.subplots(figsize=(11, 4))
    for j, variant in enumerate(colours):
        rows = [d[d.variant == variant].iloc[0] for _, d in groups]
        y = np.array([r.success_rate for r in rows])
        ax.errorbar(np.arange(len(rows)) + (j-1)*0.19, y,
                    yerr=[y-[r.success_low for r in rows], [r.success_high for r in rows]-y],
                    fmt="o", capsize=3, color=colours[variant], label=variant)
    ax.set(xticks=range(len(labels)), xticklabels=labels, ylabel="Query success probability", ylim=(-0.03, 1.05))
    ax.tick_params(axis="x", labelsize=7)
    ax.legend(title="Pointwise 95% Wilson intervals", fontsize=8)
    save(fig, "dispatch_success")
    fig, axes = plt.subplots(1, 3, figsize=(12, 4.5))
    for ax, metric, title in zip(axes, ["success_by_deadline", "completion_cost", "distance_per_query"],
                                ["Success difference (higher favours policy)", "Completion cost difference (s)", "Travel distance difference (m)"]):
        d = paired[paired.metric == metric].reset_index(drop=True)
        for i, row in d.iterrows():
            ax.errorbar(row.difference, i, xerr=[[max(0, row.difference-row.low)], [max(0, row.high-row.difference)]],
                        fmt="o", color=colours[row.variant], capsize=2)
        ax.axvline(0, color="black", lw=0.6)
        ax.set(yticks=range(len(d)), yticklabels=[f"{r.condition}/{r.architecture}/{r.variant}" for r in d.itertuples()], xlabel=title)
        ax.tick_params(axis="y", labelsize=6)
    fig.suptitle("Policy minus nearest; paired trial intervals (pointwise, no multiplicity adjustment)", fontsize=10)
    save(fig, "paired_effects")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for j, variant in enumerate(["covariance", "mixture"]):
        rows = [d[d.variant == variant].iloc[0] for _, d in groups]
        for ax, key in zip(axes, ["changed_selections", "fallback_count"]):
            ax.bar(np.arange(len(rows))+(j-0.5)*0.35, [r[key]/r.n for r in rows], width=0.35,
                   color=colours[variant], label=variant)
    for ax, ylabel in zip(axes, ["Fraction changing nearest selection", "Fallback fraction (all queries)"]):
        ax.set(xticks=range(len(labels)), xticklabels=labels, ylabel=ylabel, ylim=(0, 1.05))
        ax.tick_params(axis="x", labelsize=6)
        ax.legend(fontsize=8)
    save(fig, "policy_activity")
    coverage = pd.read_csv(folder / "endpoint_coverage.csv")
    fig, axes = plt.subplots(1, 3, figsize=(10, 3.5))
    for ax, architecture in zip(axes, ["independent", "centralized", "decentralized"]):
        for variant in ["covariance", "mixture"]:
            d = coverage[(coverage.architecture == architecture)&(coverage.variant == variant)]
            ax.errorbar(d.predicted_bound.to_numpy(), d.endpoint_coverage.to_numpy(),
                        yerr=np.array([(d.endpoint_coverage-d.low).clip(lower=0), (d.high-d.endpoint_coverage).clip(lower=0)]),
                        fmt="o-", color=colours[variant], label=variant)
        ax.plot([0, 1], [0, 1], "k--", lw=0.5)
        ax.set(title=architecture, xlabel="Mean model-based endpoint bound", ylabel="Observed endpoint coverage", xlim=(0, 1), ylim=(0, 1.05))
        ax.legend(fontsize=7)
    fig.suptitle("Coverage diagnostic; seed-cluster bootstrap intervals; bounds need not equal observed coverage", fontsize=9)
    save(fig, "endpoint_coverage")
    sensitivity = pd.read_csv(folder / "sensitivity_decisions.csv")
    fig, axes = plt.subplots(1, 3, figsize=(10, 3.5))
    for ax, architecture in zip(axes, ["independent", "centralized", "decentralized"]):
        d = sensitivity[(sensitivity.architecture == architecture)&(sensitivity.condition == "default")]
        for (split, mixture), cell in d.groupby(["split", "use_p_stay"]):
            rate = cell.groupby("threshold").changed_selection.mean()
            ax.plot(rate.index, rate.values, "o-" if split == "evaluation" else "o--",
                    color=colours["mixture" if mixture else "covariance"],
                    label=f"{split}/{'mixture' if mixture else 'covariance'}")
        ax.set(title=architecture, xlabel="Confidence threshold", ylabel="Selection-change fraction", ylim=(0, 1))
        if ax.lines:
            ax.legend(fontsize=6)
    save(fig, "threshold_sensitivity")
    changed = pd.read_csv(folder / "changed_cases.csv")
    illustrative = changed[changed.variant == "mixture"]
    if len(illustrative):
        row = illustrative.iloc[0]
        all_candidates = pd.read_csv(folder / "candidates.csv")
        cell_name = f"evaluation_{row.condition}_{row.architecture}_nearest"
        cell_folder = folder / "cells" / cell_name
        cfg = json.loads((cell_folder / "config.json").read_text())
        env = Environment(grid=np.load(cell_folder / "environment_grid.npy"),
                          resolution=cfg["resolution"], robot_radius=cfg["robot_radius"])
        pool = all_candidates[(all_candidates.split == "evaluation") &
                              (all_candidates.condition == row.condition) &
                              (all_candidates.architecture == row.architecture) &
                              (all_candidates.seed == row.seed) & (all_candidates.variant == "nearest")]
        fig, ax = plt.subplots(figsize=(7, 4.5))
        ax.imshow(env.grid, origin="lower", extent=[0, env.width, 0, env.height], cmap="Greys", alpha=0.35)
        for candidate in pool.itertuples():
            ax.plot(candidate.robot_x, candidate.robot_y, "ko", ms=4)
            ax.annotate(f"R{candidate.robot_id}", (candidate.robot_x, candidate.robot_y), xytext=(4, 4), textcoords="offset points")
            if candidate.eligibility != "eligible":
                continue
            mean, cov = np.array(json.loads(candidate.belief_mean)), np.array(json.loads(candidate.belief_cov))
            ax.plot(*mean, "x", color="#555555")
            values, vectors = np.linalg.eigh(cov)
            angle = np.degrees(np.arctan2(vectors[1, 1], vectors[0, 1]))
            ax.add_patch(Ellipse(mean, 4*np.sqrt(values[1]), 4*np.sqrt(values[0]), angle=angle,
                                 fill=False, edgecolor="#888888", alpha=0.5))
        for robot_id, label, colour in [(row.baseline_robot, "nearest", colours["nearest"]),
                                         (row.robot_id, "mixture", colours["mixture"])]:
            candidate = pool[pool.robot_id == robot_id].iloc[0]
            position = np.array([candidate.robot_x, candidate.robot_y])
            route = np.array([position] + plan_path(position, json.loads(candidate.belief_mean), env))
            ax.plot(route[:, 0], route[:, 1], "--", lw=2, color=colour, label=f"{label}: planned route for R{int(robot_id)}")
        ax.plot(row.query_true_x, row.query_true_y, "*", ms=12, color="#009E73", label="True target (offline evaluation)")
        ax.set(xlabel="x (m)", ylabel="y (m)", xlim=(0, env.width), ylim=(0, env.height),
               title=f"Illustrative changed choice: {row.architecture}, {row.condition}, seed {row.seed}")
        ax.set_aspect("equal")
        ax.legend(fontsize=7, loc="upper left")
        ax.text(0.01, 0.01, "Ellipses: 2-sigma principal axes; routes are planned, not realised trajectories",
                transform=ax.transAxes, fontsize=6)
        save(fig, "changed_choice_example")
    summary.to_latex(folder / "evaluation_table.tex", index=False, float_format="%.3f")
    paired.to_latex(folder / "paired_table.tex", index=False, float_format="%.3f")
    # Generated report notes live with the data, not among hand-edited methods.
    text = ["# Dispatch study findings\n", "Generated from saved trial CSVs. Evaluation seeds only unless stated.\n",
            "Intervals are pointwise. A zero-width bootstrap interval from identical observed differences does not establish equivalence.\n"]
    for (condition, architecture), d in summary.groupby(["condition", "architecture"]):
        text.append(f"## {condition}: {architecture}\n")
        for row in d.itertuples():
            text.append(f"- {row.variant}: {row.successes}/{row.n} successful queries; Wilson 95% interval [{row.success_low:.3f}, {row.success_high:.3f}]; completion cost {row.mean_completion_cost:.2f} s; distance {row.mean_distance:.2f} m/query; {row.changed_selections} changed choices; {row.fallback_count} fallbacks; {row.rejected} rejections; {row.unfinished} unfinished.\n")
        for row in paired[(paired.condition == condition)&(paired.architecture == architecture)&(paired.metric == "success_by_deadline")].itertuples():
            text.append(f"- {row.variant} minus nearest success difference: {row.difference:+.3f}, conservative paired 95% interval [{row.low:+.3f}, {row.high:+.3f}]; improved {row.improvements}, worsened {row.harms}.\n")
    text.extend(["\n## Interpretation constraints\n", "This study evaluates one-query, fixed-destination dispatch with teleporting relocations before the query. It does not establish performance on continuously carried targets, repeated queries or other maps. Endpoint confidence is a conservative model approximation, not a calibrated guarantee of complete dispatch success. En-route encounters can succeed despite incorrect endpoints. No threshold was selected using evaluation outcomes.\n"])
    (folder / "findings.md").write_text("\n".join(text), encoding="utf-8")
    root = Path(__file__).resolve().parents[1]
    manifest = experiment_manifest(SimConfig(), [], root)
    manifest["phase"] = "analysis"
    for key in ("config", "policy", "seeds"):
        manifest.pop(key, None)
    manifest["intervals"] = "Pointwise 95%: Wilson marginal; conservative exact paired binary; paired bootstrap continuous; seed-cluster bootstrap endpoint coverage."
    manifest["notes"] = "Analysis of frozen saved queries; simulation and analysis source versions are recorded separately."
    manifest["analysis_packages"] = {p: version(p) for p in ("scipy", "Jinja2", "pytest")}
    simulation = json.loads((folder / "study_manifest.json").read_text())
    core = {p: h for p, h in simulation["source_sha256"].items()
            if p.startswith("sim/") and p.endswith(".py") and p != "sim/dispatch_analysis.py"}
    manifest["simulation_core_unchanged"] = all(manifest["source_sha256"].get(p) == h for p, h in core.items())
    if not manifest["simulation_core_unchanged"]:
        raise ValueError("use the archived simulation core for matched sensitivity replay")
    manifest["protocol"] = json.loads((folder / "protocol.json").read_text())
    manifest["simulation_source_archive_sha256"] = hashlib.sha256((folder / "source.zip").read_bytes()).hexdigest()
    requirements = "\n".join(f"{p}=={v}" for p, v in dict(manifest["packages"], **manifest["analysis_packages"]).items()) + "\n"
    (folder / "requirements-analysis.txt").write_text(requirements)
    with zipfile.ZipFile(folder / "analysis_source.zip", "w", zipfile.ZIP_DEFLATED) as bundle:
        for path in manifest["source_sha256"]:
            bundle.write(root / path, path)
        bundle.writestr("requirements-dispatch-study.txt", requirements)
    manifest["analysis_source_archive_sha256"] = hashlib.sha256((folder / "analysis_source.zip").read_bytes()).hexdigest()
    outputs = list(folder.glob("*.csv")) + list(folder.glob("*.tex")) + list(figures.glob("*"))
    manifest["artifact_sha256"] = {p.relative_to(folder).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in outputs}
    manifest["status"] = "complete"
    (folder / "analysis_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"Wrote statistics, report tables and PNG/PDF figures to {folder}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", default="results/dispatch/study_v2")
    parser.add_argument("--paper-dir", help="also export the compact summary and two selected figures here")
    args = parser.parse_args()
    make_figures(args.dir)
    if args.paper_dir:
        export_paper_results(args.dir, args.paper_dir)
