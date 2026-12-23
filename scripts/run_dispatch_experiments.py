"""Run dispatch experiments: a matched study by default, or one explicit --config.

Examples:
  python scripts/run_dispatch_experiments.py --out results/dispatch/study_reproduction
  python scripts/run_dispatch_experiments.py --config sim/configs/dispatch_pilot.yaml --trials 3 --name quick_check
"""
import os as _os, sys as _sys  # put the repository root on the path
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import argparse
import json
import zipfile
from importlib.metadata import version
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import pandas as pd

from sim.dispatch_experiments import experiment_manifest, run_dispatch_experiment, selection_study_config
from sim.harness import SimConfig


def run_cell(job):
    labels, cfg_dict, destination, expected = job
    cfg = selection_study_config(SimConfig.from_dict(cfg_dict))
    folder = Path(destination) / cfg.name
    if folder.exists():
        manifest = json.loads((folder / "manifest.json").read_text())
        if manifest["status"] != "complete" or manifest["source_sha256"] != expected or manifest["config"] != cfg.to_dict():
            raise ValueError(f"incomplete or incompatible existing cell: {folder}; use a new output directory")
    else:
        run_dispatch_experiment(cfg, save_histories=False, verbose=False)
    queries = pd.read_csv(folder / "queries.csv")
    candidates = pd.read_csv(folder / "candidates.csv")
    for key, value in labels.items():
        queries[key], candidates[key] = value, value
    return queries, candidates


def run_study(args):
    root = Path(__file__).resolve().parents[1]
    protocol_bytes = Path(args.protocol).read_bytes()
    protocol = json.loads(protocol_bytes)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    saved = out / "protocol.json"
    if saved.exists() and saved.read_bytes() != protocol_bytes:
        raise ValueError("existing study uses a different protocol; choose a new output directory")
    saved.write_bytes(protocol_bytes)
    base = SimConfig.from_file(protocol["base_config"]).with_overrides(**protocol.get("simulation_overrides", {}))
    provenance = experiment_manifest(base, [], root)
    provenance["analysis_packages"] = {p: version(p) for p in ("scipy", "pytest", "Jinja2")}
    # Archive actual uncommitted source, not merely its hashes.
    archive = out / "source.zip"
    if archive.exists():
        previous = json.loads((out / "study_manifest.json").read_text())
        if previous["source_sha256"] != provenance["source_sha256"]:
            raise ValueError("source changed since this study started; choose a new output directory")
    else:
        with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as bundle:
            for path in provenance["source_sha256"]:
                bundle.write(root / path, path)
            if "sim/configs/dispatch_study.json" not in provenance["source_sha256"]:
                bundle.writestr("sim/configs/dispatch_study.json", protocol_bytes)
            bundle.writestr("study_protocol.json", protocol_bytes)
            bundle.writestr("requirements-study.txt", "\n".join(
                f"{p}=={v}" for p, v in dict(provenance["packages"], **provenance["analysis_packages"]).items()))
    provenance.update(status="running", protocol=protocol, workers=args.workers)
    (out / "study_manifest.json").write_text(json.dumps(provenance, indent=2))
    jobs = []
    for split, seeds in protocol["splits"].items():
        for condition, overrides in protocol["conditions"].items():
            for strategy in protocol["strategies"]:
                for variant, policy in protocol["variants"].items():
                    label = dict(split=split, condition=condition, architecture=strategy, variant=variant)
                    name = f"{split}_{condition}_{strategy}_{variant}"
                    cfg = base.with_overrides(**overrides, **policy, strategy=strategy,
                        strategy_kwargs={"absence_update": "truncate"} if strategy == "centralized" else {},
                        seed=seeds["first_seed"], n_trials=seeds["n_seeds"],
                        dispatch_confidence_threshold=protocol["confidence_threshold"],
                        output_dir=str(out / "cells"), name=name)
                    jobs.append((label, cfg.to_dict(), str(out / "cells"), provenance["source_sha256"]))
    query_frames, candidate_frames = [], []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futures = [pool.submit(run_cell, job) for job in jobs]
        for index, future in enumerate(as_completed(futures), 1):
            queries, candidates = future.result()
            query_frames.append(queries)
            candidate_frames.append(candidates)
            print(f"completed {index}/{len(jobs)} cells", flush=True)
    keys = ["split", "condition", "architecture", "variant", "seed"]
    pd.concat(query_frames).sort_values(keys).to_csv(out / "queries.csv", index=False)
    pd.concat(candidate_frames).sort_values(keys + ["robot_id"]).to_csv(out / "candidates.csv", index=False)
    provenance["status"] = "complete"
    (out / "study_manifest.json").write_text(json.dumps(provenance, indent=2))


SINGLE_OPTIONS = ("trials", "seed", "strategy", "dispatch_policy",
                  "dispatch_confidence_threshold", "dispatch_use_p_stay", "name")


def run_configuration(args):
    cfg = SimConfig.from_file(args.config)
    overrides = {key: value for key, value in vars(args).items() if key in SINGLE_OPTIONS and value is not None}
    if "trials" in overrides:
        overrides["n_trials"] = overrides.pop("trials")
    cfg = cfg.with_overrides(**overrides)
    trials = run_dispatch_experiment(cfg)
    print(trials[["seed", "n_launched", "n_rejected", "n_unfinished", "query_success_by_horizon"]].to_string(index=False))



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--protocol", help="study protocol JSON (default: sim/configs/dispatch_study.json)")
    modes.add_argument("--config", help="run one YAML/JSON configuration instead of the full study")
    parser.add_argument("--out", help="study output directory (default: results/dispatch/study_v2)")
    parser.add_argument("--workers", type=int, help="study worker processes (default: 4)")
    parser.add_argument("--trials", type=int)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--strategy", choices=["independent", "centralized", "decentralized"])
    parser.add_argument("--policy", dest="dispatch_policy", choices=["nearest_route", "confidence_constrained"])
    parser.add_argument("--confidence", dest="dispatch_confidence_threshold", type=float)
    parser.add_argument("--use-p-stay", dest="dispatch_use_p_stay", action=argparse.BooleanOptionalAction,
                        default=None, help="include relocation confidence; --no-use-p-stay gives covariance-only selection")
    parser.add_argument("--name", help="new configuration-run folder; existing results are never overwritten")
    args = parser.parse_args()
    if args.config:
        if args.out is not None or args.workers is not None:
            parser.error("--out and --workers are study options; use --name with --config")
        run_configuration(args)
    else:
        if any(getattr(args, key) is not None for key in SINGLE_OPTIONS):
            parser.error("--config is required for single-configuration overrides")
        args.protocol = args.protocol or "sim/configs/dispatch_study.json"
        args.out = args.out or "results/dispatch/study_v2"
        args.workers = 4 if args.workers is None else args.workers
        if args.workers < 1:
            parser.error("--workers must be positive")
        run_study(args)


if __name__ == "__main__":
    main()
