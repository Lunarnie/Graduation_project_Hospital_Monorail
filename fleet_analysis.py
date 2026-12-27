# -*- coding: utf-8 -*-
"""Fleet / waiting-bay / seed study, bottleneck analysis, congestion timeline and charts.

Driver for monorail_v4_9.py (Network-DES).  Stages (each writes to --out):
  1. grid        alpha x c x wait-bays x seed replications  -> grid_*.csv
  2. bottleneck  blocked vehicle-minutes per resource/category -> bottleneck_*.csv
  3. timeline    fine time series for c=3..6 at the stress alpha -> timeseries_*.csv, congestion_episodes_*.csv
  4. charts      PNG figures
  5. recommend   fleet-size recommendation from explicit pass/fail criteria -> recommendation.csv/.md

Everything is deterministic given the seeds.  No network and no extra packages needed
(matplotlib + numpy only).
"""
from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
import time
from pathlib import Path
from typing import Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import monorail_v4_9 as m

# Okabe-Ito colour-blind-safe palette
PAL = ["#0072B2", "#D55E00", "#009E73", "#CC79A7", "#E69F00", "#56B4E9", "#000000", "#F0E442"]

GROUPS = {
    "road_segment": ("perimeter_L1", "perimeter_L2", "bypass_lane", "bypass_curve"),
    "junction": ("crossover_switch", "switch_node", "wait_spur_switch", "station_node", "track_node"),
    "wait_area": ("wait_bay", "wait_connector", "parking_node", "parking_spur"),
    "lift": ("lift_cabin", "lift_landing", "landing_exit", "ground_access"),
}
CAT_TO_GROUP = {c: g for g, cs in GROUPS.items() for c in cs}


def write_csv(path: Path, rows: List[dict], fields: List[str] | None = None) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    fields = fields or list(rows[0].keys())
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)


def mean_ci(values):
    vals = [float(v) for v in values if v == v and math.isfinite(float(v))]
    if not vals:
        return math.nan, math.nan, math.nan
    mu = statistics.mean(vals)
    if len(vals) < 2:
        return mu, math.nan, math.nan
    half = m.t_critical_95(len(vals) - 1) * statistics.stdev(vals) / math.sqrt(len(vals))
    return mu, mu - half, mu + half


# --------------------------------------------------------------------------- stage 1
def run_grid(args, g, sn, T):
    jobs = []
    for alpha in args.alphas:
        for bays in args.bays:
            for c in args.cs:
                for rep in range(args.seeds):
                    jobs.append((alpha, c, rep + 1, m.BASE_SEED + rep, args.hours, args.warmup,
                                 m.MAX_ROUTINE_HOLD_MIN, False, None, m.T_FIXED_MIN,
                                 m.DEADLOCK_THRESHOLD_MIN, "grid", bays, False, m.SNAPSHOT_H))
    print(f"[grid] {len(jobs)} replications ({len(args.alphas)} alpha x {len(args.bays)} bays x "
          f"{len(args.cs)} c x {args.seeds} seeds), {args.hours:g} h each", flush=True)
    t0 = time.time()
    rows = m.run_jobs(jobs, g, sn, T, args.workers, "grid")
    print(f"[grid] done in {(time.time() - t0) / 60:.1f} min", flush=True)
    return rows


def scalar_fields(rows):
    nested = {"metric_snapshots", "resource_utilization", "episodes", "blocker_wait_min",
              "blocker_wait_events", "res_util_obs"}
    return [k for k in rows[0].keys() if k not in nested]


def summarize_grid(rows, out: Path):
    metrics = ["rho", "P_urgent_queue_le_5", "W_urgent_queue_p95_min", "W_routine_response_mean_min",
               "P95_routine_response_min", "throughput_obs_per_h", "end_queue_total",
               "queue_backlog_slope_tasks_per_h", "road_wait_total_min", "lift_empty_travel_min",
               "n_congestion_episodes", "congestion_fraction", "congestion_max_episode_min",
               "congestion_unrecovered", "unserved_tasks_total", "stuck_vehicle_count_max",
               "bypass_wait_events", "bypass_wait_total_min", "bypass_reroutes"]
    keys = sorted({(r["alpha"], r["vehicles"], r["wait_bays"]) for r in rows})
    out_rows = []
    for alpha, c, bays in keys:
        grp = [r for r in rows if (r["alpha"], r["vehicles"], r["wait_bays"]) == (alpha, c, bays)]
        row = {"alpha": alpha, "vehicles": c, "wait_bays": bays, "n_seeds": len(grp),
               "deadlock_runs": sum(1 for r in grp if int(r["deadlock_events"]) > 0),
               "global_stall_runs": sum(1 for r in grp if int(r["global_stall_events"]) > 0),
               "leak_runs": sum(1 for r in grp if int(r["resource_leaks"]) > 0),
               "head_on_swaps_resolved_total": sum(int(r["head_on_swaps_resolved"]) for r in grp)}
        for k in metrics:
            mu, lo, hi = mean_ci([r[k] for r in grp])
            row[f"{k}_mean"], row[f"{k}_lo95"], row[f"{k}_hi95"] = mu, lo, hi
        out_rows.append(row)
    write_csv(out / "grid_summary.csv", out_rows)
    return out_rows


def write_episode_rows(rows, path: Path):
    ep_rows = []
    for r in rows:
        for e in r["episodes"]:
            ep_rows.append({"alpha": r["alpha"], "vehicles": r["vehicles"], "wait_bays": r["wait_bays"],
                            "seed": r["seed"], "start_h": round(e["start_h"], 4), "end_h": round(e["end_h"], 4),
                            "duration_min": round(e["duration_min"], 2), "recovered": e["recovered"],
                            "time_to_peak_min": round(e["time_to_peak_min"], 2),
                            "peak_queue": e["peak_queue"], "peak_waiting_vehicles": e["peak_waiting_vehicles"],
                            "trigger": e["trigger"], "dominant_blocker": e["dominant_blocker"],
                            "dominant_blocker_category": (_Cls_classify(e["dominant_blocker"])
                                                          if e["dominant_blocker"] else ""),
                            "dominant_blocker_vehicle_min": round(e["dominant_blocker_vehicle_min"], 2)})
    write_csv(path, ep_rows, ["alpha", "vehicles", "wait_bays", "seed", "start_h", "end_h", "duration_min",
                              "recovered", "time_to_peak_min", "peak_queue", "peak_waiting_vehicles", "trigger",
                              "dominant_blocker", "dominant_blocker_category", "dominant_blocker_vehicle_min"])
    return ep_rows


class _Cls:
    """Tiny shim so classify_resource can be reused outside a simulation instance."""
    _cat_cache: Dict[str, str] = {}


# --------------------------------------------------------------------------- stage 2
def bottleneck_tables(rows, out: Path, duration_h: float):
    """Blocked vehicle-minutes per hour by resource and by category/group."""
    res_rows, cat_rows = [], []
    keys = sorted({(r["alpha"], r["vehicles"], r["wait_bays"]) for r in rows})
    for alpha, c, bays in keys:
        grp = [r for r in rows if (r["alpha"], r["vehicles"], r["wait_bays"]) == (alpha, c, bays)]
        n = len(grp)
        blocked: Dict[str, float] = {}
        events: Dict[str, float] = {}
        util: Dict[str, float] = {}
        for r in grp:
            for k, v in r["blocker_wait_min"].items():
                blocked[k] = blocked.get(k, 0.0) + v / n
            for k, v in r["blocker_wait_events"].items():
                events[k] = events.get(k, 0.0) + v / n
            for k, v in r["res_util_obs"].items():
                util[k] = util.get(k, 0.0) + v / n
        total_blocked = sum(blocked.values()) or 1e-12
        cat_blocked: Dict[str, float] = {}
        for k, v in blocked.items():
            cat = "unattributed" if k.startswith("unattributed") else _Cls_classify(k)
            cat_blocked[cat] = cat_blocked.get(cat, 0.0) + v
        cat_util: Dict[str, List[float]] = {}
        for k, v in util.items():
            cat_util.setdefault(_Cls_classify(k), []).append(v)
        ranked = sorted(blocked.items(), key=lambda kv: -kv[1])
        for rank, (k, v) in enumerate(ranked, 1):
            cat = "unattributed" if k.startswith("unattributed") else _Cls_classify(k)
            res_rows.append({"alpha": alpha, "vehicles": c, "wait_bays": bays, "rank": rank, "resource": k,
                             "category": cat, "group": CAT_TO_GROUP.get(cat, cat),
                             "blocked_vehicle_min_per_h": round(v / duration_h, 4),
                             "share_of_blocked_time": round(v / total_blocked, 4),
                             "wait_events_per_h": round(events.get(k, 0.0) / duration_h, 4),
                             "mean_wait_per_event_min": round(v / events[k], 4) if events.get(k) else 0.0,
                             "resource_utilization": round(util.get(k, 0.0), 4)})
        for cat in sorted(set(cat_blocked) | set(cat_util)):
            us = cat_util.get(cat, [0.0])
            cat_rows.append({"alpha": alpha, "vehicles": c, "wait_bays": bays, "category": cat,
                             "group": CAT_TO_GROUP.get(cat, cat),
                             "blocked_vehicle_min_per_h": round(cat_blocked.get(cat, 0.0) / duration_h, 4),
                             "share_of_blocked_time": round(cat_blocked.get(cat, 0.0) / total_blocked, 4),
                             "n_resources": len(us), "mean_utilization": round(statistics.mean(us), 4),
                             "max_utilization": round(max(us), 4)})
    write_csv(out / "bottleneck_by_resource.csv", res_rows)
    write_csv(out / "bottleneck_by_category.csv", cat_rows)
    return res_rows, cat_rows


_CLS_SIM = None


def _Cls_classify(key: str) -> str:
    global _CLS_SIM
    if _CLS_SIM is None:
        g, sn = m.build_graph()
        _CLS_SIM = m.NetworkDES(g, sn, {}, 0.0, 1, 1, 1.0, 0.0)
    return _CLS_SIM.classify_resource(key)


# --------------------------------------------------------------------------- stage 3
def run_timeline(args, g, sn, T, c_list, bays, alpha):
    jobs = [(alpha, c, 1, m.BASE_SEED + s, args.hours, args.warmup, m.MAX_ROUTINE_HOLD_MIN, False, None,
             m.T_FIXED_MIN, m.DEADLOCK_THRESHOLD_MIN, "timeline", bays, True, m.SNAPSHOT_H)
            for c in c_list for s in range(args.ts_seeds)]
    print(f"[timeline] {len(jobs)} runs with full snapshots (alpha={alpha}, bays={bays})", flush=True)
    return m.run_jobs(jobs, g, sn, T, args.workers, "timeline")


def write_timeseries(rows, out: Path):
    ts = []
    for r in rows:
        for s in r["metric_snapshots"]:
            d = {"alpha": r["alpha"], "vehicles": r["vehicles"], "wait_bays": r["wait_bays"], "seed": r["seed"]}
            d.update({k: (round(v, 5) if isinstance(v, float) else v) for k, v in s.items()})
            ts.append(d)
    write_csv(out / "timeseries_all.csv", ts)
    return ts


# --------------------------------------------------------------------------- stage 4 (charts)
def rolling(x, w):
    x = np.asarray(x, float)
    if len(x) < w:
        return x
    k = np.ones(w) / w
    return np.convolve(np.pad(x, (w - 1, 0), mode="edge"), k, mode="valid")


def series_for(ts, c, seed_idx_first=True):
    sel = [t for t in ts if t["vehicles"] == c]
    seeds = sorted({t["seed"] for t in sel})
    sel = [t for t in sel if t["seed"] == seeds[0]]
    sel.sort(key=lambda t: t["time_h"])
    return sel


def make_charts(ts_rows, run_rows, grid_summary, cat_rows, out: Path, bays_ts, alpha_ts, rec_c, args):
    figdir = out / "charts"
    figdir.mkdir(parents=True, exist_ok=True)
    cs = sorted({t["vehicles"] for t in ts_rows})
    win = max(1, int(round(1.0 / m.SNAPSHOT_H)))  # 1-hour rolling window

    def style(ax, title, ylabel):
        ax.set_title(title, loc="left", fontsize=11, fontweight="bold")
        ax.set_ylabel(ylabel)
        ax.set_xlabel("Simulation time (h)")
        ax.grid(alpha=0.25)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)

    # Fig 1: rho over time
    fig, ax = plt.subplots(figsize=(10, 4.5))
    for i, c in enumerate(cs):
        s = series_for(ts_rows, c)
        ax.plot([t["time_h"] for t in s], rolling([t["rho_instant"] for t in s], win), color=PAL[i], lw=1.6, label=f"c={c}")
    ax.axhline(m.RHO_TARGET, color="#555", ls="--", lw=1)
    ax.text(args.warmup, m.RHO_TARGET + 0.01, f"rho target {m.RHO_TARGET}", fontsize=8, color="#555")
    ax.axvline(args.warmup, color="#999", lw=0.8)
    ax.set_ylim(0, 1.05)
    style(ax, f"Vehicle utilisation rho over time (1 h rolling mean, alpha={alpha_ts}, bays={bays_ts}, seed 1)", "rho (busy vehicles / fleet)")
    ax.legend(ncol=len(cs), frameon=False, loc="lower right")
    fig.tight_layout(); fig.savefig(figdir / "fig1_rho_over_time.png", dpi=150); plt.close(fig)

    # Fig 2: backlog small multiples with congestion episodes shaded
    fig, axes = plt.subplots(len(cs), 1, figsize=(10, 2.3 * len(cs)), sharex=True)
    axes = np.atleast_1d(axes)
    for i, c in enumerate(cs):
        s = series_for(ts_rows, c)
        ax = axes[i]
        ax.plot([t["time_h"] for t in s], [t["queue_total"] for t in s], color=PAL[i], lw=1.2, label="queued tasks")
        ax.plot([t["time_h"] for t in s], [t["tasks_in_system"] for t in s], color="#888", lw=0.9, ls=":", label="tasks in system")
        ax.axhline(m.CONG_QUEUE_ON, color="#B22", lw=0.8, ls="--")
        seed0 = s[0]["seed"]
        rr = [r for r in run_rows if r["vehicles"] == c and r["seed"] == seed0][0]
        for e in rr["episodes"]:
            ax.axvspan(e["start_h"], e["end_h"], color="#D55E00" if e["recovered"] else "#B22222", alpha=0.18, lw=0)
        ax.set_ylabel(f"c={c}\ntasks")
        ax.grid(alpha=0.25)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        if i == 0:
            ax.set_title(f"Backlog over time; shaded = congestion episode (dashed line = onset threshold {m.CONG_QUEUE_ON}); alpha={alpha_ts}, bays={bays_ts}", loc="left", fontsize=11, fontweight="bold")
            ax.legend(frameon=False, loc="upper left", ncol=2)
    axes[-1].set_xlabel("Simulation time (h)")
    fig.tight_layout(); fig.savefig(figdir / "fig2_backlog_over_time.png", dpi=150); plt.close(fig)

    # Fig 3: throughput over time vs arrivals
    fig, ax = plt.subplots(figsize=(10, 4.5))
    for i, c in enumerate(cs):
        s = series_for(ts_rows, c)
        ax.plot([t["time_h"] for t in s], rolling([t["throughput_per_h"] for t in s], win), color=PAL[i], lw=1.6, label=f"c={c} completed")
    s = series_for(ts_rows, cs[0])
    ax.plot([t["time_h"] for t in s], rolling([t["arrivals_per_h"] for t in s], win), color="#555", lw=1.2, ls="--", label="arrivals (demand)")
    ax.axvline(args.warmup, color="#999", lw=0.8)
    style(ax, f"Completed tasks per hour vs demand (1 h rolling mean, alpha={alpha_ts}, bays={bays_ts})", "tasks / hour")
    ax.legend(ncol=3, frameon=False, loc="lower right")
    fig.tight_layout(); fig.savefig(figdir / "fig3_throughput_over_time.png", dpi=150); plt.close(fig)

    # Fig 4: resource-category utilisation over time (recommended c) + blocked-time stack
    c_show = rec_c if rec_c in cs else cs[len(cs) // 2]
    s = series_for(ts_rows, c_show)
    cats = [c for c in m.RESOURCE_CATEGORIES if not c.endswith("_node") or c in ("lift_landing", "wait_bay")]
    mean_util = {c: float(np.mean([t[f"util_{c}"] for t in s])) for c in cats}
    top = sorted(cats, key=lambda c: -mean_util[c])[:6]
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    for i, cat in enumerate(top):
        axes[0].plot([t["time_h"] for t in s], rolling([t[f"util_{cat}"] for t in s], win), color=PAL[i], lw=1.4, label=cat)
    axes[0].set_ylim(0, 1.02)
    style(axes[0], f"Resource-category occupancy over time, top 6 (c={c_show}, alpha={alpha_ts}, bays={bays_ts})", "share of resources occupied")
    axes[0].set_xlabel("")
    axes[0].legend(ncol=3, frameon=False, fontsize=8, loc="upper right")
    groups = list(GROUPS)
    stack = [[sum(t[f"blocked_min_{cat}"] for cat in GROUPS[gname] if f"blocked_min_{cat}" in t) / m.SNAPSHOT_H / 60.0
              for t in s] for gname in groups]
    axes[1].stackplot([t["time_h"] for t in s], [rolling(x, win) for x in stack], labels=groups,
                      colors=PAL[:len(groups)], alpha=0.85)
    style(axes[1], "Vehicles blocked, by resource group (1 h rolling mean)", "vehicles stopped (avg)")
    axes[1].legend(ncol=4, frameon=False, fontsize=8, loc="upper right")
    fig.tight_layout(); fig.savefig(figdir / "fig4_resource_utilization_over_time.png", dpi=150); plt.close(fig)

    # Fig 5: fleet / bay comparison from the grid (metrics vs c, one panel per metric)
    panels = [("rho", "rho (mean, 95% CI)", m.RHO_TARGET),
              ("P_urgent_queue_le_5", "P(urgent queue wait <= 5 min)", m.P_URGENT_TARGET),
              ("congestion_fraction", "share of time in congestion", None),
              ("end_queue_total", "queued tasks at horizon", None)]
    alphas = sorted({r["alpha"] for r in grid_summary})
    a_show = max(alphas)
    bays_list = sorted({r["wait_bays"] for r in grid_summary})
    fig, axes = plt.subplots(1, len(panels), figsize=(15, 4))
    for ax, (key, label, thr) in zip(axes, panels):
        for j, b in enumerate(bays_list):
            rows = sorted([r for r in grid_summary if r["alpha"] == a_show and r["wait_bays"] == b],
                          key=lambda r: r["vehicles"])
            x = [r["vehicles"] for r in rows]
            y = np.array([r[f"{key}_mean"] for r in rows])
            lo = np.array([r[f"{key}_lo95"] for r in rows]); hi = np.array([r[f"{key}_hi95"] for r in rows])
            ax.plot(x, y, marker="o", color=PAL[j], label=f"{b} bays")
            if np.all(np.isfinite(lo)):
                ax.fill_between(x, lo, hi, color=PAL[j], alpha=0.12, lw=0)
        if thr is not None:
            ax.axhline(thr, color="#555", ls="--", lw=1)
        ax.set_xticks(sorted({r["vehicles"] for r in grid_summary}))
        ax.set_xlabel("fleet size c")
        ax.set_title(label, loc="left", fontsize=10, fontweight="bold")
        ax.grid(alpha=0.25)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
    axes[0].legend(frameon=False)
    fig.suptitle(f"Fleet size and waiting bays (alpha={a_show}, {args.seeds} seeds, 95% CI)", x=0.01, ha="left", fontsize=12)
    fig.tight_layout(); fig.savefig(figdir / "fig5_fleet_bay_comparison.png", dpi=150); plt.close(fig)

    # Fig 6: bottleneck by category at the stress alpha, rec c, chosen bays
    sel = [r for r in cat_rows if r["alpha"] == a_show and r["vehicles"] == c_show and r["wait_bays"] == bays_ts
           and r["category"] != "unattributed"]
    sel.sort(key=lambda r: -r["blocked_vehicle_min_per_h"])
    sel = [r for r in sel if r["blocked_vehicle_min_per_h"] > 0][:10]
    fig, ax = plt.subplots(figsize=(10, 4.5))
    if sel:
        gnames = list(GROUPS)
        colors = [PAL[gnames.index(r["group"])] if r["group"] in gnames else "#999" for r in sel]
        ax.barh([r["category"] for r in sel][::-1], [r["blocked_vehicle_min_per_h"] for r in sel][::-1], color=colors[::-1])
        for k, r in enumerate(sel[::-1]):
            ax.text(r["blocked_vehicle_min_per_h"], k, f"  {100 * r['share_of_blocked_time']:.0f}%", va="center", fontsize=8)
    style(ax, f"Where vehicles wait (c={c_show}, alpha={a_show}, bays={bays_ts}; mean over seeds)", "")
    ax.set_xlabel("blocked vehicle-minutes per hour")
    fig.tight_layout(); fig.savefig(figdir / "fig6_bottleneck_by_category.png", dpi=150); plt.close(fig)
    return sorted(p.name for p in figdir.glob("*.png"))


# --------------------------------------------------------------------------- stage 5
def recommend(grid_summary, out: Path):
    """Pass/fail per (c, bays) across *all* tested alphas, using the model's own hard criteria."""
    alphas = sorted({r["alpha"] for r in grid_summary})
    combos = sorted({(r["vehicles"], r["wait_bays"]) for r in grid_summary})
    rows = []
    for c, b in combos:
        per = [r for r in grid_summary if r["vehicles"] == c and r["wait_bays"] == b]
        fails = []
        for r in per:
            a = r["alpha"]
            if not (r["rho_hi95"] <= m.RHO_TARGET):
                fails.append(f"a={a}:rho_hi95={r['rho_hi95']:.3f}>{m.RHO_TARGET}")
            if a > 0 and not (r["P_urgent_queue_le_5_lo95"] >= m.P_URGENT_TARGET):
                fails.append(f"a={a}:P_urgent_lo95={r['P_urgent_queue_le_5_lo95']:.3f}<{m.P_URGENT_TARGET}")
            slope_hi = r["queue_backlog_slope_tasks_per_h_hi95"]
            if not (slope_hi <= m.BACKLOG_SLOPE_TOLERANCE):
                fails.append(f"a={a}:backlog_slope_hi95={slope_hi:.3f}")
            if r["deadlock_runs"] or r["global_stall_runs"] or r["leak_runs"]:
                fails.append(f"a={a}:deadlock/stall/leak runs={r['deadlock_runs']}/{r['global_stall_runs']}/{r['leak_runs']}")
            if r["congestion_unrecovered_mean"] > 0:
                fails.append(f"a={a}:unrecovered_congestion={r['congestion_unrecovered_mean']:.2f}/run")
        worst_cf = max(r["congestion_fraction_mean"] for r in per)
        worst_ep = max(r["congestion_max_episode_min_mean"] for r in per)
        worst_p95 = max(r["P95_routine_response_min_mean"] for r in per)
        rows.append({"vehicles": c, "wait_bays": b, "pass_all_alphas": not fails,
                     "worst_congestion_fraction": round(worst_cf, 4),
                     "worst_mean_max_episode_min": round(worst_ep, 1),
                     "worst_routine_P95_response_min": round(worst_p95, 1),
                     "failed_criteria": " | ".join(fails[:6]) + (" ..." if len(fails) > 6 else "")})
    write_csv(out / "recommendation.csv", rows)
    passing = [r for r in rows if r["pass_all_alphas"]]
    pick = None
    if passing:
        passing.sort(key=lambda r: (r["vehicles"], r["wait_bays"], r["worst_congestion_fraction"]))
        pick = passing[0]
    return rows, pick


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="fleet_study")
    ap.add_argument("--seeds", type=int, default=8)
    ap.add_argument("--hours", type=float, default=300.0)
    ap.add_argument("--warmup", type=float, default=30.0)
    ap.add_argument("--alphas", type=float, nargs="+", default=list(m.ALPHAS))
    ap.add_argument("--cs", type=int, nargs="+", default=[3, 4, 5, 6])
    ap.add_argument("--bays", type=int, nargs="+", default=[2, 4, 6])
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--ts-seeds", type=int, default=1, help="seeds with full time series per c")
    ap.add_argument("--ts-alpha", type=float, default=0.20)
    ap.add_argument("--quick", action="store_true", help="smoke test: 2 seeds, 60 h")
    args = ap.parse_args()
    if args.quick:
        args.seeds, args.hours, args.warmup = 2, 60.0, 6.0
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    g, sn = m.build_graph()
    T = m.all_pairs(g)

    rows = run_grid(args, g, sn, T)
    write_csv(out / "grid_replications.csv", [{k: r[k] for k in scalar_fields(rows)} for r in rows])
    gs = summarize_grid(rows, out)
    write_episode_rows(rows, out / "grid_congestion_episodes.csv")
    res_rows, cat_rows = bottleneck_tables(rows, out, args.hours - args.warmup)
    rec_rows, pick = recommend(gs, out)

    # timeline at the chosen (or default) bay count
    bays_ts = pick["wait_bays"] if pick else (6 if 6 in args.bays else args.bays[-1])
    ts_runs = run_timeline(args, g, sn, T, args.cs, bays_ts, args.ts_alpha)
    ts = write_timeseries(ts_runs, out)
    write_episode_rows(ts_runs, out / "congestion_episodes_timeline.csv")
    rec_c = pick["vehicles"] if pick else args.cs[len(args.cs) // 2]
    figs = make_charts(ts, ts_runs, gs, cat_rows, out, bays_ts, args.ts_alpha, rec_c, args)
    print("[charts]", ", ".join(figs))
    print("[recommendation]", pick if pick else "NO (c, bays) combination passed all criteria")
    print("outputs ->", out.resolve())


if __name__ == "__main__":
    main()
