#!/usr/bin/env python3
"""Fair benchmark & compliance harness for Decode the Storm strategies.

Usage (from dts/ directory):
    python tester/benchmark.py
    python tester/benchmark.py --suite public
    python tester/benchmark.py --only baseline,safe_greedy,hybrid_best
    python tester/benchmark.py --skip-determinism  # faster during tuning iterations
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path
from typing import Any

TESTER_DIR = Path(__file__).resolve().parent
DTS_ROOT = TESTER_DIR.parent
if str(DTS_ROOT) not in sys.path:
    sys.path.insert(0, str(DTS_ROOT))

import run as dts_run
from skyfleet.scoring import aggregate_round_scores
from skyfleet.security import validate_bot_source
from tester.generate_maps import HOLDOUT_DIR, TUNE_DIR, generate_all


def discover_bots(only: set[str] | None = None) -> list[tuple[str, Path]]:
    bots: list[tuple[str, Path]] = []
    baseline = DTS_ROOT / "bot.py"
    if baseline.is_file():
        bots.append(("baseline", baseline))

    strat_dir = DTS_ROOT / "strategies"
    if strat_dir.is_dir():
        for sub in sorted(strat_dir.iterdir()):
            cand = sub / "bot.py"
            if sub.is_dir() and cand.is_file():
                bots.append((sub.name, cand))

    teamcode = DTS_ROOT / "TEAMCODE.py"
    if teamcode.is_file() and (only is None or "TEAMCODE" in only):
        # Include TEAMCODE only if explicitly requested via --only to avoid duplicate listing
        if only is not None and "TEAMCODE" in only:
            bots.append(("TEAMCODE", teamcode))

    if only is not None:
        bots = [(name, p) for name, p in bots if name in only]
    return bots


def load_suites(suite_filter: str) -> dict[str, list[Path]]:
    if not list(TUNE_DIR.glob("*.json")) or not list(HOLDOUT_DIR.glob("*.json")):
        generate_all()

    public_maps = sorted((DTS_ROOT / "scenarios").glob("*.json"))
    tune_maps = sorted(TUNE_DIR.glob("*.json"))
    holdout_maps = sorted(HOLDOUT_DIR.glob("*.json"))

    all_suites = {
        "public": public_maps,
        "tune": tune_maps,
        "holdout": holdout_maps,
    }
    if suite_filter == "all":
        return all_suites
    return {suite_filter: all_suites[suite_filter]}


def evaluate_bot(
    name: str,
    bot_path: Path,
    suites: dict[str, list[Path]],
    check_determinism: bool = True,
) -> tuple[bool, str, list[dict[str, Any]]]:
    """Run security, sandbox, timing, optional determinism, and full map suite."""
    source = bot_path.read_text(encoding="utf-8-sig", errors="replace")
    sec_ok, sec_errs = validate_bot_source(source)
    if not sec_ok:
        return False, "SECURITY_FAIL: " + "; ".join(sec_errs[:3]), []

    try:
        cls, _, mod, load_cpu_ms = dts_run._load_controller_class(
            bot_path, sandboxed=True, suppress_output=True
        )
    except BaseException as exc:
        return False, f"LOAD_FAIL: {type(exc).__name__}: {exc}", []

    rows: list[dict[str, Any]] = []
    disq_reason = ""
    det_checked = False

    for suite_name, paths in suites.items():
        for spath in paths:
            try:
                res = dts_run._run_single_scenario(
                    cls,
                    spath,
                    record_replay=(check_determinism and not det_checked),
                    team_name=name,
                    bot_mod=mod,
                    load_cpu_ms=load_cpu_ms,
                    suppress_output=True,
                )
            except dts_run.FleetDraftError as exc:
                disq_reason = f"DRAFT_INVALID on {spath.stem}: {exc}"
                return False, disq_reason, rows
            except BaseException as exc:
                disq_reason = f"RUNTIME_ERR on {spath.stem}: {type(exc).__name__}: {exc}"
                return False, disq_reason, rows

            # Timing limits
            if res["init_cpu_ms"] > dts_run.MAX_INIT_CPU_MS:
                return False, f"INIT_TIMEOUT ({res['init_cpu_ms']:.1f}ms) on {spath.stem}", rows
            if res["cpu_total_ms"] > dts_run.MAX_TOTAL_CPU_MS:
                return False, f"CPU_TIMEOUT ({res['cpu_total_ms']:.1f}ms) on {spath.stem}", rows
            if res["max_tick_ms"] > dts_run.MAX_TICK_WALL_MS:
                return False, f"WALL_TIMEOUT ({res['max_tick_ms']:.1f}ms) on {spath.stem}", rows

            # Determinism check on first scenario (reloads fresh sandboxed instance)
            if check_determinism and not det_checked:
                det_checked = True
                try:
                    cls2, _, mod2, load_cpu2 = dts_run._load_controller_class(
                        bot_path, sandboxed=True, suppress_output=True
                    )
                    res2 = dts_run._run_single_scenario(
                        cls2,
                        spath,
                        record_replay=True,
                        team_name=name,
                        bot_mod=mod2,
                        load_cpu_ms=load_cpu2,
                        suppress_output=True,
                    )
                    det_ok, det_msg = dts_run._compare_determinism(res, res2)
                    if not det_ok:
                        return False, f"NON_DETERMINISTIC on {spath.stem}: {det_msg}", rows
                except BaseException as exc:
                    return False, f"DET_ERR on {spath.stem}: {exc}", rows

            sc = res["score"]
            c = sc["components"]
            st = sc["stats"]
            fs = res["fleet_summary"]
            rows.append(
                {
                    "strategy": name,
                    "suite": suite_name,
                    "scenario_id": res["scenario_id"],
                    "score": sc["total_score"],
                    "delivery_value": c["delivery_value"],
                    "ontime_sla": c["ontime_sla"],
                    "energy_efficiency": c["energy_efficiency"],
                    "fleet_safety": c["fleet_safety"],
                    "early_bonus": c.get("early_bonus", 0.0),
                    "delivered": st["delivered_orders"],
                    "total_orders": st["total_orders"],
                    "ontime": st["ontime_orders"],
                    "late": st["late_orders"],
                    "recon_scanned": st["recon_scanned"],
                    "recon_total": st["recon_total"],
                    "crashes": st["crashed_drones"],
                    "nfz_hits": st["nfz_violations"],
                    "invalid_actions": st["invalid_actions"],
                    "init_cpu_ms": res["init_cpu_ms"],
                    "decide_cpu_ms": res["cpu_total_ms"],
                    "max_tick_ms": res["max_tick_ms"],
                    "fleet": f"S{fs.get('SCOUT',0)}/R{fs.get('RUNNER',0)}/H{fs.get('HEAVY',0)}/${fs.get('total_cost',0)}",
                }
            )

    return True, "PASS", rows


def summarize_suite(rows: list[dict[str, Any]], suite_filter: set[str]) -> dict[str, Any]:
    sub = [r for r in rows if r["suite"] in suite_filter]
    if not sub:
        return {"avg": 0.0, "worst": 0.0, "agg": 0.0, "crashes": 0, "nfz": 0, "invalid": 0, "cpu_ms": 0.0, "deliv": 0}
    scores = [float(r["score"]) for r in sub]
    agg = aggregate_round_scores(scores)
    return {
        "avg": agg["avg_score"],
        "worst": agg["min_score"],
        "agg": agg["final_score"],
        "crashes": sum(int(r["crashes"]) for r in sub),
        "nfz": sum(int(r["nfz_hits"]) for r in sub),
        "invalid": sum(int(r["invalid_actions"]) for r in sub),
        "cpu_ms": round(sum(float(r["decide_cpu_ms"]) for r in sub) / len(sub), 1),
        "deliv": sum(int(r["delivered"]) for r in sub),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Benchmark all Decode the Storm strategies.")
    parser.add_argument("--suite", default="all", choices=["all", "public", "tune", "holdout"])
    parser.add_argument("--only", default=None, help="Comma-separated strategy names to run")
    parser.add_argument("--skip-determinism", action="store_true")
    parser.add_argument("--no-csv", action="store_true")
    parser.add_argument("--details", action="store_true", help="Print per-map table")
    parser.add_argument(
        "--rank-by",
        default="holdout",
        choices=["holdout", "all", "public", "tune"],
        help="Suite aggregate (0.7*avg+0.3*worst) used for primary ranking",
    )
    args = parser.parse_args()

    only = {s.strip() for s in args.only.split(",") if s.strip()} if args.only else None
    bots = discover_bots(only)
    suites = load_suites(args.suite)

    all_rows: list[dict[str, Any]] = []
    summaries: list[dict[str, Any]] = []

    print(f"Benchmarking {len(bots)} controller(s) across suites: {list(suites.keys())}")
    for name, bpath in bots:
        ok, status, rows = evaluate_bot(
            name, bpath, suites, check_determinism=not args.skip_determinism
        )
        all_rows.extend(rows)

        pub_s = summarize_suite(rows, {"public"})
        tune_s = summarize_suite(rows, {"tune"})
        hold_s = summarize_suite(rows, {"holdout"})
        comb_s = summarize_suite(rows, set(suites.keys()))

        # Primary ranking metric
        if args.suite != "all":
            rank_agg = comb_s["agg"]
        elif args.rank_by == "holdout":
            rank_agg = hold_s["agg"]
        elif args.rank_by == "public":
            rank_agg = pub_s["agg"]
        elif args.rank_by == "tune":
            rank_agg = tune_s["agg"]
        else:
            rank_agg = comb_s["agg"]

        summaries.append(
            {
                "strategy": name,
                "qualified": ok,
                "status": status,
                "public_avg": pub_s["avg"],
                "public_worst": pub_s["worst"],
                "public_agg": pub_s["agg"],
                "tune_avg": tune_s["avg"],
                "tune_worst": tune_s["worst"],
                "tune_agg": tune_s["agg"],
                "holdout_avg": hold_s["avg"],
                "holdout_worst": hold_s["worst"],
                "holdout_agg": hold_s["agg"],
                "all_avg": comb_s["avg"],
                "all_worst": comb_s["worst"],
                "all_agg": comb_s["agg"],
                "crashes": comb_s["crashes"],
                "nfz_hits": comb_s["nfz"],
                "invalid_actions": comb_s["invalid"],
                "avg_cpu_ms": comb_s["cpu_ms"],
                "rank_agg": rank_agg if ok else -1.0,
            }
        )

    # Rank strictly on selected 0.7*avg + 0.3*worst, disqualified last
    summaries.sort(
        key=lambda s: (
            1 if s["qualified"] else 0,
            s["rank_agg"],
            s["all_agg"],
            s["public_agg"],
            -s["crashes"],
            -s["nfz_hits"],
            -s["invalid_actions"],
            -s["avg_cpu_ms"],
        ),
        reverse=True,
    )

    if args.details and all_rows:
        print("\n" + "=" * 124)
        print("PER-MAP RESULTS")
        print("=" * 124)
        print(
            f"{'Strategy':<14} | {'Suite':<7} | {'Scenario':<26} | {'Score':>7} | "
            f"{'Deliv':>7} | {'Cr':>2} | {'NFZ':>3} | {'Inv':>3} | {'CPU(ms)':>7} | {'Fleet':<14}"
        )
        print("-" * 124)
        for r in all_rows:
            deliv = f"{r['delivered']}/{r['total_orders']}"
            print(
                f"{r['strategy']:<14} | {r['suite']:<7} | {r['scenario_id']:<26} | "
                f"{r['score']:>7.2f} | {deliv:>7} | {r['crashes']:>2} | {r['nfz_hits']:>3} | "
                f"{r['invalid_actions']:>3} | {r['decide_cpu_ms']:>7.1f} | {r['fleet']:<14}"
            )

    rank_label = args.rank_by if args.suite == "all" else args.suite
    print("\n" + "=" * 132)
    print(f"STRATEGY LEADERBOARD (Ranked by {rank_label} 0.70*Avg + 0.30*Worst; Disqualified at bottom)")
    print("=" * 132)
    print(
        f"{'Rank':>4} | {'Strategy':<16} | {'Status':<6} | "
        f"{'Pub Agg (Avg/Min)':<20} | {'Tune Agg (Avg/Min)':<20} | {'Hold Agg (Avg/Min)':<20} | "
        f"{'All Agg':>7} | {'Cr':>3} | {'NFZ':>3} | {'Inv':>3} | {'CPU':>6}"
    )
    print("-" * 132)
    for idx, s in enumerate(summaries, start=1):
        st = "PASS" if s["qualified"] else "DISQ"
        pub_str = f"{s['public_agg']:6.2f} ({s['public_avg']:5.1f}/{s['public_worst']:5.1f})"
        tune_str = f"{s['tune_agg']:6.2f} ({s['tune_avg']:5.1f}/{s['tune_worst']:5.1f})"
        hold_str = f"{s['holdout_agg']:6.2f} ({s['holdout_avg']:5.1f}/{s['holdout_worst']:5.1f})"
        print(
            f"{idx:>4} | {s['strategy']:<16} | {st:<6} | "
            f"{pub_str:<20} | {tune_str:<20} | {hold_str:<20} | "
            f"{s['all_agg']:>7.2f} | {s['crashes']:>3} | {s['nfz_hits']:>3} | "
            f"{s['invalid_actions']:>3} | {s['avg_cpu_ms']:>5.1f}ms"
        )
        if not s["qualified"]:
            print(f"       -> {s['status']}")
    print("=" * 132)

    if not args.no_csv and args.only is None and args.suite == "all":
        per_map_csv = TESTER_DIR / "results_per_map.csv"
        if all_rows:
            with per_map_csv.open("w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
                w.writeheader()
                w.writerows(all_rows)
        summary_csv = TESTER_DIR / "results_summary.csv"
        if summaries:
            with summary_csv.open("w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(summaries[0].keys()))
                w.writeheader()
                w.writerows(summaries)
        print(f"Saved CSVs -> {per_map_csv.name}, {summary_csv.name}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
