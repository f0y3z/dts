#!/usr/bin/env python3
"""Generate and evaluate 8 brand-new unseen extreme stress scenarios in tester/maps_stress/.

Covers hidden private-round archetypes described in docs/RULES_AND_SCORING.md:
  1. ultra_low_budget      ($520 budget, tight fleet)
  2. archipelago_5hubs     (5 scattered island hubs, 2 recon zones, archipelago biome)
  3. mega_205_surge        (205 orders, 60% perishable, tight deadlines)
  4. heavy_freight_storm   (45% orders >7.5 kg, 3 surging storms, strong wind)
  5. blackout_cascade      (4 rotating blackouts across all hubs, 1-2 pads)
  6. corner_hub_spoke      (hubs clustered in SW corner, drops across NE frontier)
  7. nfz_labyrinth         (4 overlapping dynamic NFZs across central corridors)
  8. kitchen_sink_final    (all hazards combined: 195 orders, 2 recons, 3 storms, 3 NFZs, 3 blackouts)
"""

from __future__ import annotations

import json
import math
import random
import sys
from pathlib import Path
from typing import Any

TESTER_DIR = Path(__file__).resolve().parent
DTS_ROOT = TESTER_DIR.parent
if str(DTS_ROOT) not in sys.path:
    sys.path.insert(0, str(DTS_ROOT))

import run as dts_run
from skyfleet.scoring import aggregate_round_scores

STRESS_DIR = TESTER_DIR / "maps_stress"


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def _make_synthetic_scenario(
    sid: str,
    name: str,
    biome: str,
    seed: int,
    budget: int,
    hubs: list[dict[str, Any]],
    *,
    num_orders: int = 165,
    heavy_frac: float = 0.22,
    perishable_frac: float = 0.35,
    crit_frac: float = 0.22,
    urg_frac: float = 0.35,
    wind_scale: float = 6.0,
    storms: list[dict[str, Any]] | None = None,
    nfzs: list[dict[str, Any]] | None = None,
    blackouts: list[dict[str, Any]] | None = None,
    recon_zones: list[dict[str, Any]] | None = None,
    hidden_per_zone: int = 6,
    frontier_east: bool = False,
) -> dict[str, Any]:
    rng = random.Random(seed)

    # Wind schedule every 20-35 ticks
    wind_sched = []
    t = 0
    while t < 240:
        wind_sched.append({
            "tick": t,
            "vx": round(rng.uniform(-wind_scale, wind_scale), 2),
            "vy": round(rng.uniform(-wind_scale, wind_scale), 2),
        })
        t += rng.randint(20, 35)

    # Valid default fleet under budget
    default_fleet = []
    spent = 0
    pat = ["RUNNER", "SCOUT", "HEAVY"]
    costs = {"SCOUT": 80, "RUNNER": 110, "HEAVY": 150}
    idx = 0
    while len(default_fleet) < 12:
        dc = pat[idx % 3]
        if spent + costs[dc] <= budget:
            default_fleet.append({"drone_class": dc, "home_hub": hubs[idx % len(hubs)]["id"]})
            spent += costs[dc]
            idx += 1
        elif spent + 80 <= budget:
            default_fleet.append({"drone_class": "SCOUT", "home_hub": hubs[idx % len(hubs)]["id"]})
            spent += 80
            idx += 1
        else:
            break

    orders: list[dict[str, Any]] = []
    for k in range(num_orders):
        hub = rng.choice(hubs)
        if frontier_east:
            ox = round(rng.uniform(420.0, 955.0), 1)
            oy = round(rng.uniform(55.0, 945.0), 1)
        else:
            # Mix local & cross-map drops
            if rng.random() < 0.70:
                ang = rng.uniform(0.0, 2.0 * math.pi)
                dist = rng.uniform(90.0, 380.0)
                ox = round(_clamp(hub["x"] + math.cos(ang) * dist, 40.0, 960.0), 1)
                oy = round(_clamp(hub["y"] + math.sin(ang) * dist, 40.0, 960.0), 1)
            else:
                ox = round(rng.uniform(45.0, 955.0), 1)
                oy = round(rng.uniform(45.0, 955.0), 1)

        r_w = rng.random()
        if r_w < heavy_frac:
            w = round(rng.uniform(7.8, 14.8), 1)
        elif r_w < heavy_frac + 0.32:
            w = round(rng.uniform(4.2, 7.4), 1)
        else:
            w = round(rng.uniform(1.0, 3.9), 1)

        r_p = rng.random()
        if r_p < crit_frac:
            pri = "CRITICAL"
            rew = round(rng.uniform(130.0, 210.0), 1)
        elif r_p < crit_frac + urg_frac:
            pri = "URGENT"
            rew = round(rng.uniform(100.0, 170.0), 1)
        else:
            pri = "STANDARD"
            rew = round(rng.uniform(75.0, 135.0), 1)

        perish = rng.random() < perishable_frac
        decay = round(rng.uniform(0.020, 0.035), 3) if perish else 0.0
        spawn = 0 if k < 12 else rng.randint(2, 208)
        d_to_h = math.hypot(ox - hub["x"], oy - hub["y"])
        min_span = max(20, int(d_to_h / 24.0) + 12)
        span = rng.randint(min_span, min_span + 22)
        grace = rng.randint(18, 30)
        dl = min(234, spawn + span)
        ex = min(239, dl + grace)
        orders.append({
            "id": f"O{k+1:03d}",
            "x": ox,
            "y": oy,
            "hub_id": hub["id"],
            "origin_hub_id": hub["id"],
            "weight": w,
            "priority": pri,
            "spawn_tick": spawn,
            "deadline_tick": dl,
            "expire_tick": ex,
            "base_reward": rew,
            "perishable": perish,
            "decay_rate": decay,
        })
    orders.sort(key=lambda o: (o["spawn_tick"], o["id"]))

    hidden_orders: list[dict[str, Any]] = []
    h_idx = 1
    for rz in (recon_zones or []):
        nearest_h = min(hubs, key=lambda h: math.hypot(h["x"] - rz["x"], h["y"] - rz["y"]))
        for _ in range(hidden_per_zone):
            ang = rng.uniform(0.0, 2.0 * math.pi)
            dist = rng.uniform(40.0, 180.0)
            ox = round(_clamp(rz["x"] + math.cos(ang) * dist, 45.0, 955.0), 1)
            oy = round(_clamp(rz["y"] + math.sin(ang) * dist, 45.0, 955.0), 1)
            pri = "CRITICAL" if rng.random() < 0.6 else "URGENT"
            w = round(rng.uniform(1.2, 6.2), 1)
            hidden_orders.append({
                "id": f"HO{h_idx:03d}",
                "recon_zone_id": rz["id"],
                "x": ox,
                "y": oy,
                "hub_id": nearest_h["id"],
                "origin_hub_id": nearest_h["id"],
                "weight": w,
                "priority": pri,
                "rel_deadline": rng.randint(24, 38),
                "rel_expire": rng.randint(48, 65),
                "base_reward": round(rng.uniform(145.0, 225.0), 1),
                "perishable": rng.random() < 0.45,
                "decay_rate": 0.025,
            })
            h_idx += 1

    return {
        "id": sid,
        "name": name,
        "biome": biome,
        "seed": seed,
        "max_ticks": 240,
        "fleet_budget": budget,
        "max_fleet_size": 14,
        "hubs": hubs,
        "default_fleet": default_fleet,
        "wind_schedule": wind_sched,
        "storms": storms or [],
        "no_fly_zones": nfzs or [],
        "hub_blackouts": blackouts or [],
        "recon_zones": recon_zones or [],
        "orders": orders,
        "hidden_orders": hidden_orders,
    }


def generate_stress_maps() -> list[Path]:
    STRESS_DIR.mkdir(parents=True, exist_ok=True)
    specs = [
        _make_synthetic_scenario(
            "stress_01_ultra_low_budget", "Stress: Ultra-Low Budget ($520)", "valley", 3001, 520,
            [{"id": "H1", "name": "Alpha", "x": 240.0, "y": 260.0, "charge_pads": 2},
             {"id": "H2", "name": "Beta", "x": 760.0, "y": 740.0, "charge_pads": 2}],
            num_orders=150, heavy_frac=0.20, wind_scale=7.0,
            storms=[{"id": "S1", "x": 500.0, "y": 500.0, "vx": 2.2, "vy": -1.8, "radius": 85.0,
                     "surges": [{"warn_tick": 70, "start_tick": 80, "end_tick": 130, "surge_radius": 120.0}]}],
            nfzs=[{"id": "NFZ1", "x": 460.0, "y": 420.0, "radius": 80.0, "warn_tick": 45, "start_tick": 60, "end_tick": 125}],
            blackouts=[{"id": "BO1", "hub_id": "H1", "warn_tick": 85, "start_tick": 100, "end_tick": 140}],
        ),
        _make_synthetic_scenario(
            "stress_02_archipelago_5hubs", "Stress: 5-Hub Archipelago + 2 Recons", "archipelago", 3002, 1080,
            [{"id": "H1", "name": "NW Isle", "x": 160.0, "y": 170.0, "charge_pads": 2},
             {"id": "H2", "name": "NE Isle", "x": 840.0, "y": 180.0, "charge_pads": 2},
             {"id": "H3", "name": "Center Atoll", "x": 500.0, "y": 500.0, "charge_pads": 2},
             {"id": "H4", "name": "SW Isle", "x": 180.0, "y": 830.0, "charge_pads": 1},
             {"id": "H5", "name": "SE Isle", "x": 830.0, "y": 820.0, "charge_pads": 1}],
            num_orders=175, wind_scale=9.0,
            storms=[{"id": "S1", "x": 350.0, "y": 400.0, "vx": 2.5, "vy": 1.6, "radius": 78.0, "surges": []},
                    {"id": "S2", "x": 680.0, "y": 620.0, "vx": -2.0, "vy": -2.1, "radius": 82.0,
                     "surges": [{"warn_tick": 110, "start_tick": 120, "end_tick": 165, "surge_radius": 115.0}]}],
            nfzs=[{"id": "NFZ1", "x": 500.0, "y": 290.0, "radius": 75.0, "warn_tick": 55, "start_tick": 70, "end_tick": 135}],
            blackouts=[{"id": "BO1", "hub_id": "H3", "warn_tick": 95, "start_tick": 110, "end_tick": 155}],
            recon_zones=[{"id": "RZ1", "x": 500.0, "y": 120.0, "radius": 70.0, "active_tick": 20, "expire_tick": 180},
                         {"id": "RZ2", "x": 500.0, "y": 880.0, "radius": 70.0, "active_tick": 35, "expire_tick": 195}],
        ),
        _make_synthetic_scenario(
            "stress_03_mega_205_surge", "Stress: 205-Order Cold-Chain Surge", "urban_night", 3003, 980,
            [{"id": "H1", "name": "North", "x": 500.0, "y": 200.0, "charge_pads": 2},
             {"id": "H2", "name": "West", "x": 200.0, "y": 720.0, "charge_pads": 2},
             {"id": "H3", "name": "East", "x": 800.0, "y": 720.0, "charge_pads": 2}],
            num_orders=205, perishable_frac=0.60, crit_frac=0.35, wind_scale=6.5,
            storms=[{"id": "S1", "x": 500.0, "y": 540.0, "vx": 1.8, "vy": -1.5, "radius": 88.0, "surges": []}],
            nfzs=[{"id": "NFZ1", "x": 380.0, "y": 460.0, "radius": 85.0, "warn_tick": 40, "start_tick": 55, "end_tick": 115},
                  {"id": "NFZ2", "x": 640.0, "y": 500.0, "radius": 85.0, "warn_tick": 125, "start_tick": 140, "end_tick": 195}],
            blackouts=[{"id": "BO1", "hub_id": "H1", "warn_tick": 65, "start_tick": 80, "end_tick": 120},
                       {"id": "BO2", "hub_id": "H2", "warn_tick": 140, "start_tick": 155, "end_tick": 195}],
        ),
        _make_synthetic_scenario(
            "stress_04_heavy_freight_gale", "Stress: Heavy Freight + 3 Storms + Gale", "coastal_gale", 3004, 1020,
            [{"id": "H1", "name": "Port W", "x": 180.0, "y": 500.0, "charge_pads": 3},
             {"id": "H2", "name": "Port N", "x": 520.0, "y": 190.0, "charge_pads": 2},
             {"id": "H3", "name": "Port S", "x": 780.0, "y": 760.0, "charge_pads": 2}],
            num_orders=160, heavy_frac=0.45, wind_scale=13.5,
            storms=[{"id": "S1", "x": 360.0, "y": 350.0, "vx": 2.4, "vy": 1.8, "radius": 85.0,
                     "surges": [{"warn_tick": 40, "start_tick": 50, "end_tick": 100, "surge_radius": 118.0}]},
                    {"id": "S2", "x": 660.0, "y": 450.0, "vx": -2.2, "vy": 2.0, "radius": 80.0, "surges": []},
                    {"id": "S3", "x": 480.0, "y": 760.0, "vx": 2.6, "vy": -2.2, "radius": 76.0, "surges": []}],
            nfzs=[{"id": "NFZ1", "x": 500.0, "y": 500.0, "radius": 90.0, "warn_tick": 75, "start_tick": 90, "end_tick": 155}],
        ),
        _make_synthetic_scenario(
            "stress_05_blackout_cascade", "Stress: Rotating Blackout Cascade (1-Pad)", "urban_night", 3005, 860,
            [{"id": "H1", "name": "Grid 1", "x": 220.0, "y": 240.0, "charge_pads": 1},
             {"id": "H2", "name": "Grid 2", "x": 780.0, "y": 240.0, "charge_pads": 1},
             {"id": "H3", "name": "Grid 3", "x": 500.0, "y": 780.0, "charge_pads": 2}],
            num_orders=165, wind_scale=7.5,
            storms=[{"id": "S1", "x": 500.0, "y": 420.0, "vx": -2.0, "vy": 1.4, "radius": 82.0, "surges": []}],
            blackouts=[{"id": "BO1", "hub_id": "H1", "warn_tick": 25, "start_tick": 40, "end_tick": 85},
                       {"id": "BO2", "hub_id": "H2", "warn_tick": 75, "start_tick": 90, "end_tick": 135},
                       {"id": "BO3", "hub_id": "H3", "warn_tick": 125, "start_tick": 140, "end_tick": 185},
                       {"id": "BO4", "hub_id": "H1", "warn_tick": 170, "start_tick": 185, "end_tick": 225}],
            recon_zones=[{"id": "RZ1", "x": 500.0, "y": 140.0, "radius": 75.0, "active_tick": 25, "expire_tick": 190}],
        ),
        _make_synthetic_scenario(
            "stress_06_corner_hub_spoke", "Stress: SW Corner Hubs -> East Frontier", "mountain_frontier", 3006, 1050,
            [{"id": "H1", "name": "SW Base", "x": 130.0, "y": 840.0, "charge_pads": 3},
             {"id": "H2", "name": "Mid Ridge", "x": 380.0, "y": 560.0, "charge_pads": 2},
             {"id": "H3", "name": "NW Outpost", "x": 180.0, "y": 240.0, "charge_pads": 2}],
            num_orders=155, wind_scale=8.5, frontier_east=True,
            storms=[{"id": "S1", "x": 620.0, "y": 480.0, "vx": -1.8, "vy": 2.3, "radius": 90.0,
                     "surges": [{"warn_tick": 95, "start_tick": 105, "end_tick": 155, "surge_radius": 125.0}]}],
            nfzs=[{"id": "NFZ1", "x": 520.0, "y": 520.0, "radius": 85.0, "warn_tick": 45, "start_tick": 60, "end_tick": 120}],
            blackouts=[{"id": "BO1", "hub_id": "H2", "warn_tick": 100, "start_tick": 115, "end_tick": 155}],
            recon_zones=[{"id": "RZ1", "x": 860.0, "y": 260.0, "radius": 85.0, "active_tick": 20, "expire_tick": 185}],
            hidden_per_zone=8,
        ),
        _make_synthetic_scenario(
            "stress_07_nfz_labyrinth", "Stress: 4-NFZ Corridor Labyrinth", "urban_night", 3007, 940,
            [{"id": "H1", "name": "Hub A", "x": 180.0, "y": 500.0, "charge_pads": 2},
             {"id": "H2", "name": "Hub B", "x": 820.0, "y": 500.0, "charge_pads": 2},
             {"id": "H3", "name": "Hub C", "x": 500.0, "y": 170.0, "charge_pads": 2},
             {"id": "H4", "name": "Hub D", "x": 500.0, "y": 830.0, "charge_pads": 2}],
            num_orders=170, wind_scale=7.0,
            storms=[{"id": "S1", "x": 500.0, "y": 500.0, "vx": 1.6, "vy": 1.6, "radius": 78.0, "surges": []}],
            nfzs=[{"id": "NFZ1", "x": 380.0, "y": 380.0, "radius": 85.0, "warn_tick": 15, "start_tick": 30, "end_tick": 110},
                  {"id": "NFZ2", "x": 620.0, "y": 620.0, "radius": 85.0, "warn_tick": 25, "start_tick": 40, "end_tick": 125},
                  {"id": "NFZ3", "x": 620.0, "y": 380.0, "radius": 85.0, "warn_tick": 105, "start_tick": 120, "end_tick": 205},
                  {"id": "NFZ4", "x": 380.0, "y": 620.0, "radius": 85.0, "warn_tick": 115, "start_tick": 130, "end_tick": 215}],
        ),
        _make_synthetic_scenario(
            "stress_08_kitchen_sink", "Stress: Kitchen Sink Final (195 Orders)", "archipelago", 3008, 920,
            [{"id": "H1", "name": "Alpha", "x": 200.0, "y": 240.0, "charge_pads": 2},
             {"id": "H2", "name": "Beta", "x": 790.0, "y": 260.0, "charge_pads": 2},
             {"id": "H3", "name": "Gamma", "x": 230.0, "y": 780.0, "charge_pads": 1},
             {"id": "H4", "name": "Delta", "x": 770.0, "y": 760.0, "charge_pads": 1}],
            num_orders=195, heavy_frac=0.30, perishable_frac=0.45, wind_scale=10.5,
            storms=[{"id": "S1", "x": 480.0, "y": 360.0, "vx": 2.3, "vy": -1.7, "radius": 82.0,
                     "surges": [{"warn_tick": 65, "start_tick": 75, "end_tick": 125, "surge_radius": 116.0}]},
                    {"id": "S2", "x": 540.0, "y": 660.0, "vx": -2.4, "vy": 1.5, "radius": 78.0, "surges": []}],
            nfzs=[{"id": "NFZ1", "x": 500.0, "y": 500.0, "radius": 90.0, "warn_tick": 35, "start_tick": 50, "end_tick": 120},
                  {"id": "NFZ2", "x": 350.0, "y": 500.0, "radius": 80.0, "warn_tick": 135, "start_tick": 150, "end_tick": 215}],
            blackouts=[{"id": "BO1", "hub_id": "H1", "warn_tick": 45, "start_tick": 60, "end_tick": 100},
                       {"id": "BO2", "hub_id": "H2", "warn_tick": 115, "start_tick": 130, "end_tick": 170},
                       {"id": "BO3", "hub_id": "H4", "warn_tick": 165, "start_tick": 180, "end_tick": 220}],
            recon_zones=[{"id": "RZ1", "x": 500.0, "y": 140.0, "radius": 75.0, "active_tick": 20, "expire_tick": 175},
                         {"id": "RZ2", "x": 500.0, "y": 870.0, "radius": 75.0, "active_tick": 30, "expire_tick": 185}],
        ),
    ]

    paths: list[Path] = []
    for sc in specs:
        out = STRESS_DIR / f"{sc['id']}.json"
        out.write_text(json.dumps(sc, indent=2), encoding="utf-8")
        paths.append(out)
    return paths


def main() -> int:
    paths = generate_stress_maps()
    bots = [
        ("baseline", DTS_ROOT / "bot.py"),
        ("batch_router", DTS_ROOT / "strategies" / "batch_router" / "bot.py"),
        ("auction", DTS_ROOT / "strategies" / "auction" / "bot.py"),
        ("TEAMCODE", DTS_ROOT / "TEAMCODE.py"),
    ]
    print(f"Testing {len(bots)} bots on {len(paths)} brand-new unseen synthetic stress scenarios:")
    print("=" * 124)
    print(f"{'Bot':<13} | {'Scenario':<28} | {'Score':>7} | {'Deliv':>7} | {'Rec':>3} | {'Cr':>2} | {'NFZ':>3} | {'Inv':>3} | {'CPU(ms)':>7} | {'Fleet':<14}")
    print("-" * 124)

    summary = []
    for bname, bpath in bots:
        cls, _, mod, lcpu = dts_run._load_controller_class(bpath, sandboxed=True, suppress_output=True)
        scores = []
        tot_cr = tot_nfz = tot_inv = 0
        cpus = []
        for sp in paths:
            res = dts_run._run_single_scenario(cls, sp, record_replay=False, team_name=bname, bot_mod=mod, load_cpu_ms=lcpu, suppress_output=True)
            sc = res["score"]
            st = sc["stats"]
            fs = res["fleet_summary"]
            scores.append(sc["total_score"])
            tot_cr += st["crashed_drones"]
            tot_nfz += st["nfz_violations"]
            tot_inv += st["invalid_actions"]
            cpus.append(res["cpu_total_ms"])
            fl = f"S{fs.get('SCOUT',0)}/R{fs.get('RUNNER',0)}/H{fs.get('HEAVY',0)}/${fs.get('total_cost',0)}"
            print(f"{bname:<13} | {res['scenario_id']:<28} | {sc['total_score']:>7.2f} | {st['delivered_orders']:>3}/{st['total_orders']:<3} | {st['recon_scanned']}/{st['recon_total']} | {st['crashed_drones']:>2} | {st['nfz_violations']:>3} | {st['invalid_actions']:>3} | {res['cpu_total_ms']:>7.1f} | {fl:<14}")
        agg = aggregate_round_scores(scores)
        summary.append((agg["final_score"], bname, agg["avg_score"], agg["min_score"], tot_cr, tot_nfz, tot_inv, sum(cpus)/len(cpus)))
        print("-" * 124)

    summary.sort(reverse=True)
    print("\nUNSEEN EXTREME STRESS SUITE LEADERBOARD (0.70*Avg + 0.30*Min)")
    print("=" * 94)
    for rank, (fin, bname, avg, mn, cr, nfz, inv, cpu) in enumerate(summary, 1):
        print(f"#{rank} {bname:<13} | Agg={fin:6.2f} (Avg={avg:6.2f}, Min={mn:6.2f}) | Cr={cr:2d} | NFZ={nfz:2d} | Inv={inv:2d} | CPU={cpu:6.1f}ms")
    print("=" * 94)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
