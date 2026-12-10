"""Accuracy and search-efficiency metrics computed from the per-step log.

Definitions (decision 1, see README "Metrics"):

* Every alive robot holds its own guess of each target.  A robot's error is the
  distance from its belief mean to the true target position.
* A robot with no belief yet is scored as if it guessed the centre of the
  building (``Environment.centre``): it is not dropped, so a lone informed
  robot cannot stand in for the whole team.
* A failed robot is excluded from the moment it fails.
* Per time step the alive robots' errors are combined in four ways:
    mean    average error           -> headline (``rmse_mean``)
    frac    share within tolerance  -> companion (``frac_robots_localised``)
    worst   largest error           -> robustness view (``rmse_worst``)
    best    smallest error          -> "does anyone know" (``rmse_best``)
  RMSE = sqrt(time-average of the per-step mean of squared errors).
* Search efficiency: first time *every* alive robot is within tolerance
  (``time_all_localised``, headline) and first time *any* robot is
  (``time_any_localised``), each with a success flag before the time limit.
  With several targets, the time is when the last target reached that state.

Failure impact (unexpected failures, see ``failure_impact``): for each robot or
coordinator failure, the team's mean error in a window just before vs just
after it, and how long until it is back to the pre-failure level.
"""
from __future__ import annotations

from typing import Dict, List

import numpy as np
import pandas as pd


def eval_error_column(df: pd.DataFrame) -> pd.Series:
    """Error used for metrics: ``error_eval`` if logged, else raw ``error``
    (older logs) with failed robots masked out."""
    if "error_eval" in df:
        return df["error_eval"]
    err = df["error"].copy()
    if "robot_failed" in df:
        err[df["robot_failed"].astype(bool)] = np.nan
    return err


def per_step(df: pd.DataFrame, threshold: float = 1.0) -> pd.DataFrame:
    """One row per (t, target_id) with mean / mse / worst / best / frac / n_alive."""
    d = df.assign(_e=eval_error_column(df)).dropna(subset=["_e"])
    if d.empty:
        return pd.DataFrame(columns=["t", "target_id", "mean", "mse", "worst", "best", "frac", "n_alive"])
    d = d.assign(_sq=d["_e"] ** 2, _in=(d["_e"] <= threshold).astype(float))
    g = d.groupby(["t", "target_id"])
    out = pd.DataFrame({
        "mean": g["_e"].mean(), "mse": g["_sq"].mean(), "worst": g["_e"].max(),
        "best": g["_e"].min(), "frac": g["_in"].mean(), "n_alive": g["_e"].size(),
    })
    return out.reset_index()


def _first_time(steps: pd.DataFrame, mask: pd.Series) -> float:
    """Per target, first t where mask holds; the max over targets (NaN if any never)."""
    times = []
    for tid in steps["target_id"].unique():
        sel = steps[(steps["target_id"] == tid) & mask]
        if sel.empty:
            return np.nan
        times.append(float(sel["t"].min()))
    return max(times) if times else np.nan


def accuracy_metrics(df: pd.DataFrame, threshold: float = 1.0) -> Dict[str, float]:
    steps = per_step(df, threshold)
    if steps.empty:
        return {}
    has_belief = df.loc[eval_error_column(df).notna(), "has_belief"] if "has_belief" in df else None
    t_all = _first_time(steps, steps["worst"] <= threshold)
    t_any = _first_time(steps, steps["best"] <= threshold)
    last_t = steps["t"].max()
    final = steps[steps["t"] == last_t]
    return {
        "rmse_mean": float(np.sqrt(steps["mse"].mean())),
        "mean_error": float(steps["mean"].mean()),
        "rmse_worst": float(np.sqrt((steps["worst"] ** 2).mean())),
        "rmse_best": float(np.sqrt((steps["best"] ** 2).mean())),
        "frac_robots_localised": float(steps["frac"].mean()),
        "frac_robots_with_belief": float(has_belief.mean()) if has_belief is not None and len(has_belief) else np.nan,
        "time_all_localised": t_all,
        "search_success_all": float(not np.isnan(t_all)),
        "time_any_localised": t_any,
        "search_success_any": float(not np.isnan(t_any)),
        "final_error_mean": float(final["mean"].mean()),
    }


def _team_mean_series(df: pd.DataFrame, exclude_robot: int = None) -> pd.Series:
    """Per-step team mean error (averaged over targets), optionally without one robot."""
    d = df if exclude_robot is None else df[df["robot_id"] != exclude_robot]
    steps = per_step(d)
    if steps.empty:
        return pd.Series(dtype=float)
    return steps.groupby("t")["mean"].mean()


def failure_impact(df: pd.DataFrame, events: pd.DataFrame, before: float = 10.0,
                   after: float = 30.0) -> List[Dict[str, float]]:
    """One row per failure event.

    * robot failure: measured on the *surviving* robots (the failed one is left
      out of both windows), so the number is the effect on the rest of the team;
    * coordinator failure: measured on all alive robots.

    ``err_before`` = mean team error in [t_f - before, t_f), ``err_after`` = in
    [t_f, t_f + after], ``increase`` = after - before, ``recovery_time`` = time
    from t_f until the team error is first back at or below ``err_before``
    (NaN if never within the trial).  Windows are clipped at the trial edges.
    """
    if events is None or events.empty or df.empty:
        return []
    rows = []
    fails = events[events["event"].isin(["robot_failure", "coordinator_failure"])]
    for _, e in fails.iterrows():
        t_f = float(e["t"])
        robot = int(e["robot_id"]) if e["event"] == "robot_failure" else None
        series = _team_mean_series(df, exclude_robot=robot)
        pre = series[(series.index >= t_f - before) & (series.index < t_f)]
        post = series[(series.index >= t_f) & (series.index <= t_f + after)]
        err_before = float(pre.mean()) if len(pre) else np.nan
        err_after = float(post.mean()) if len(post) else np.nan
        rec = np.nan
        if not np.isnan(err_before):
            back = series[(series.index >= t_f) & (series <= err_before + 1e-9)]
            rec = float(back.index[0] - t_f) if len(back) else np.nan
        rows.append({"t": t_f, "kind": "robot" if robot is not None else "coordinator", "robot_id": robot,
                     "err_before": err_before, "err_after": err_after,
                     "increase": err_after - err_before, "recovery_time": rec})
    return rows


def failure_impact_summary(df: pd.DataFrame, events: pd.DataFrame, before: float = 10.0,
                           after: float = 30.0) -> Dict[str, float]:
    """Per-trial means of ``failure_impact`` rows, separately for robot and
    coordinator failures (NaN when the trial had none of that kind)."""
    rows = pd.DataFrame(failure_impact(df, events, before, after))
    out: Dict[str, float] = {}
    for kind in ("robot", "coordinator"):
        sel = rows[rows["kind"] == kind] if not rows.empty else rows
        for col in ("err_before", "err_after", "increase", "recovery_time"):
            out[f"{kind}_failure_{col}"] = float(sel[col].mean()) if len(sel) else np.nan
        out[f"{kind}_failure_recovered"] = float(sel["recovery_time"].notna().mean()) if len(sel) else np.nan
    return out


def relocation_impact(df: pd.DataFrame, events: pd.DataFrame, threshold: float = 1.0,
                      window: float = 30.0, carried: bool = True) -> List[Dict[str, float]]:
    """One row per target move, to measure relocation handling (the whole-run
    RMSE averages it away because moves are rare).

    A move starts at its ``relocation`` event (t_start) and ends at the
    matching ``arrival`` (t_end; equal to t_start for teleports).  Its interval
    runs until the target's next move starts or the trial ends (t_next).

    ``err_mean``  = mean team error over [t_start, min(t_end + window, t_next)),
                    i.e. while the target is carried and just after it is put down;
    ``time_any`` / ``time_all`` = time from t_end until the best / worst alive
                    robot is within ``threshold``, censored at t_next - t_end
                    (restricted mean: a move never relocalised counts as the
                    whole time available);
    ``found_any`` / ``found_all`` = 1 if that happened before t_next.
    Moves whose carry had not finished by the end of the trial are skipped.
    The set of moves depends only on the seed, so rows pair across strategies.
    """
    if events is None or events.empty or df.empty or "event" not in events:
        return []
    steps = per_step(df, threshold)
    if steps.empty:
        return []
    t_end_trial = float(steps["t"].max())
    rows = []
    for tid in steps["target_id"].unique():
        s = steps[steps["target_id"] == tid].set_index("t").sort_index()
        ev = events[events.get("target_id") == tid] if "target_id" in events else events.iloc[0:0]
        starts = np.sort(ev.loc[ev["event"] == "relocation", "t"].to_numpy(float))
        arrivals = np.sort(ev.loc[ev["event"] == "arrival", "t"].to_numpy(float))
        for k, t0 in enumerate(starts):
            last = k + 1 == len(starts)
            t_next = np.inf if last else float(starts[k + 1])   # last move: up to and including the final step
            if carried:
                after = arrivals[(arrivals >= t0) & (arrivals <= t_next)]
                if not len(after):
                    continue                    # still being carried at the end
                t1 = float(after[0])
            else:
                t1 = float(t0)                  # teleport
            if t1 >= t_next or t1 >= t_end_trial:
                continue
            win = s[(s.index >= t0) & (s.index < min(t1 + window, t_next))]
            post = s[(s.index >= t1) & (s.index < t_next)]
            avail = (t_end_trial if last else t_next) - t1
            row = {"target_id": tid, "t_start": float(t0), "t_end": t1, "available": avail,
                   "err_mean": float(win["mean"].mean()) if len(win) else np.nan}
            for name, col in (("any", "best"), ("all", "worst")):
                hit = post[post[col] <= threshold]
                found = len(hit) > 0
                row[f"found_{name}"] = float(found)
                row[f"time_{name}"] = float(hit.index[0] - t1) if found else avail
            rows.append(row)
    return rows


def relocation_summary(df: pd.DataFrame, events: pd.DataFrame, threshold: float = 1.0,
                       window: float = 30.0, carried: bool = True) -> Dict[str, float]:
    """Per-trial means of ``relocation_impact`` rows (NaN if no completed move)."""
    rows = pd.DataFrame(relocation_impact(df, events, threshold, window, carried))
    keys = ("err_mean", "time_any", "time_all", "found_any", "found_all")
    out: Dict[str, float] = {"n_moves_scored": int(len(rows))}
    for k in keys:
        out[f"reloc_{k}"] = float(rows[k].mean()) if len(rows) else np.nan
    return out


CHI2_2DOF_95 = 5.991


def consistency_metrics(df: pd.DataFrame) -> Dict[str, float]:
    """How well each robot's stated uncertainty matches its actual error, over
    alive robots holding an estimate.  With a consistent filter the normalised
    error d' P^-1 d is chi-square with 2 dof: mean 2, and 95% of steps below
    5.99.  ``nees_median`` is robust to the tail after unseen moves; above 2
    means overconfident, below 2 underconfident."""
    if "nees" not in df:
        return {}
    v = df["nees"].dropna()
    if v.empty:
        return {"nees_mean": np.nan, "nees_median": np.nan, "nees_frac_in_95": np.nan}
    out = {"nees_mean": float(v.mean()), "nees_median": float(v.median()),
           "nees_frac_in_95": float((v <= CHI2_2DOF_95).mean())}
    if "cover_pred" in df:
        out.update(mixture_calibration(df))
    return out


def mixture_calibration(df: pd.DataFrame, bins: int = 5) -> Dict[str, float]:
    """Calibration of the estimate read as a mixture: with probability ``p_stay``
    the target is inside the Gaussian, else anywhere in the area.  For every
    step, ``cover_pred`` is the probability that the true position lies inside
    the Gaussian's 95% ellipse; ``mix_cov_obs`` is how often it did.  ``mix_ece``
    is the mean gap between the two over bins of the predicted probability
    (0 = calibrated) and ``mix_logscore`` the mean log density of the truth
    (higher is better)."""
    v = df.dropna(subset=["nees", "cover_pred"])
    if v.empty:
        return {"mix_cov_pred": np.nan, "mix_cov_obs": np.nan, "mix_ece": np.nan, "mix_logscore": np.nan}
    hit = (v["nees"] <= CHI2_2DOF_95).astype(float)
    edges = np.quantile(v["cover_pred"], np.linspace(0, 1, bins + 1))
    idx = np.clip(np.searchsorted(edges[1:-1], v["cover_pred"], side="right"), 0, bins - 1)
    ece = sum(abs(hit[idx == k].mean() - v["cover_pred"][idx == k].mean()) * (idx == k).mean()
              for k in range(bins) if (idx == k).any())
    return {"mix_cov_pred": float(v["cover_pred"].mean()), "mix_cov_obs": float(hit.mean()),
            "mix_ece": float(ece), "mix_logscore": float(v["logscore"].mean())}


def gating_metrics(log, ok: float = 1.0, bad: float = 3.0, confident: float = 0.5) -> Dict[str, float]:
    """False resets and missed relocations of the innovation gate, scored with
    the truth.  ``log`` has one row per gate decision with the belief's real
    error before the sighting (``prior_error``) and the std it claimed.

    * ``gate_false_outlier_rate``: of the decisions where the belief was right
      (error <= ``ok`` m), the share flagged as an outlier (noise taken for a
      relocation); ``gate_false_reset_rate``: the share that actually reset.
    * ``gate_missed_rate``: of the decisions where the belief was confidently
      wrong (error >= ``bad`` m while claiming a std <= ``confident`` m: the
      target had moved), the share accepted as an ordinary measurement (the
      movement smoothed away as noise).  A belief that admits it is unsure is
      not counted: fusing a far sighting into it is the right thing to do.
      ``gate_missed_small_rate`` is the same for short moves (error from
      ``bad / 2`` to ``bad``)."""
    keys = ("gate_decisions", "gate_false_outlier_rate", "gate_false_reset_rate", "gate_missed_rate",
            "gate_missed_small_rate")
    if not log:
        return {k: np.nan for k in keys}
    d = pd.DataFrame(log)
    good = d[d["prior_error"] <= ok]
    sure = d[d["prior_std"] <= confident]
    wrong = sure[sure["prior_error"] >= bad]
    small = sure[(sure["prior_error"] >= 0.5 * bad) & (sure["prior_error"] < bad)]      # a short move
    return {"gate_decisions": float(len(d)),
            "gate_false_outlier_rate": float(good["outlier"].mean()) if len(good) else np.nan,
            "gate_false_reset_rate": float(good["reset"].mean()) if len(good) else np.nan,
            "gate_missed_rate": float((~wrong["outlier"]).mean()) if len(wrong) else np.nan,
            "gate_missed_small_rate": float((~small["outlier"]).mean()) if len(small) else np.nan}
