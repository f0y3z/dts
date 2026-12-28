#!/usr/bin/env python3
"""Deterministic perturbed scenario generator for Decode the Storm benchmarking.

Generates two disjoint sets of stress-test scenarios from the 4 public maps:
  - tester/maps_tune/     (6 maps for tuning and ablation)
  - tester/maps_holdout/  (6 held-out maps for fair final comparison)

Never modifies scenarios/ or skyfleet/.
"""

from __future__ import annotations

import copy
import json
import math
import random
from pathlib import Path
from typing import Any

DTS_ROOT = Path(__file__).resolve().parent.parent
SCENARIOS_DIR = DTS_ROOT / "scenarios"
TESTER_DIR = Path(__file__).resolve().parent
TUNE_DIR = TESTER_DIR / "maps_tune"
HOLDOUT_DIR = TESTER_DIR / "maps_holdout"


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _load_base(stem: str) -> dict[str, Any]:
    path = SCENARIOS_DIR / f"{stem}.json"
    return json.loads(path.read_text(encoding="utf-8-sig"))


def _perturb_scenario(
    base: dict[str, Any],
    new_id: str,
    new_name: str,
    seed: int,
    *,
    budget_mult: float = 1.0,
    budget_abs: int | None = None,
    pad_delta: int = 0,
    pad_cap: int | None = None,
    weight_mult: float = 1.0,
    heavy_boost_prob: float = 0.0,
    drop_jitter: float = 65.0,
    hazard_jitter: float = 60.0,
    wind_mult: float = 1.0,
    extra_blackouts: int = 0,
    extra_storm: bool = False,
    extra_orders_count: int = 0,
    move_recon: bool = False,
) -> dict[str, Any]:
    rng = random.Random(seed)
    sc = copy.deepcopy(base)
    sc["id"] = new_id
    sc["name"] = new_name
    sc["seed"] = seed

    # 1. Fleet budget perturbation
    if budget_abs is not None:
        sc["fleet_budget"] = int(budget_abs)
    else:
        sc["fleet_budget"] = max(400, int(round(sc["fleet_budget"] * budget_mult / 10.0) * 10))

    # Adjust default_fleet so it stays valid under reduced budget
    specs_cost = {"SCOUT": 80, "RUNNER": 110, "HEAVY": 150}
    if "default_fleet" in sc and sc["default_fleet"]:
        kept = []
        spent = 0
        for d in sc["default_fleet"]:
            c = specs_cost[d["drone_class"]]
            if spent + c <= sc["fleet_budget"]:
                kept.append(d)
                spent += c
        if not kept:
            kept = [{"drone_class": "SCOUT", "home_hub": sc["hubs"][0]["id"]}]
        sc["default_fleet"] = kept
    if "drones" in sc and sc["drones"]:
        kept = []
        spent = 0
        for d in sc["drones"]:
            c = specs_cost[d["drone_class"]]
            if spent + c <= sc["fleet_budget"]:
                kept.append(d)
                spent += c
        if not kept:
            kept = [sc["drones"][0]]
        sc["drones"] = kept

    # 2. Charging pad shortages
    for h in sc["hubs"]:
        pads = max(1, int(h["charge_pads"]) + pad_delta)
        if pad_cap is not None:
            pads = min(pads, pad_cap)
        h["charge_pads"] = pads

    # 3. Wind scaling
    for w in sc.get("wind_schedule", []):
        w["vx"] = round(float(w["vx"]) * wind_mult + rng.uniform(-2.0, 2.0), 2)
        w["vy"] = round(float(w["vy"]) * wind_mult + rng.uniform(-2.0, 2.0), 2)

    # 4. Move storms & NFZs
    for s in sc.get("storms", []):
        s["x"] = round(_clamp(float(s["x"]) + rng.uniform(-hazard_jitter, hazard_jitter), 140.0, 860.0), 1)
        s["y"] = round(_clamp(float(s["y"]) + rng.uniform(-hazard_jitter, hazard_jitter), 140.0, 860.0), 1)
        s["vx"] = round(float(s.get("vx", 0.0)) + rng.uniform(-0.8, 0.8), 2)
        s["vy"] = round(float(s.get("vy", 0.0)) + rng.uniform(-0.8, 0.8), 2)

    if extra_storm:
        sc.setdefault("storms", []).append(
            {
                "id": f"S_EX_{seed % 100}",
                "x": round(rng.uniform(260.0, 740.0), 1),
                "y": round(rng.uniform(260.0, 740.0), 1),
                "vx": round(rng.choice([-2.2, -1.6, 1.6, 2.2]), 2),
                "vy": round(rng.choice([-2.0, -1.4, 1.4, 2.0]), 2),
                "radius": 76.0,
                "surges": [
                    {
                        "warn_tick": 115,
                        "start_tick": 125,
                        "end_tick": 170,
                        "surge_radius": 106.0,
                    }
                ],
            }
        )

    for z in sc.get("no_fly_zones", []):
        z["x"] = round(_clamp(float(z["x"]) + rng.uniform(-hazard_jitter, hazard_jitter), 160.0, 840.0), 1)
        z["y"] = round(_clamp(float(z["y"]) + rng.uniform(-hazard_jitter, hazard_jitter), 160.0, 840.0), 1)
        shift_t = rng.randint(-12, 12)
        st = max(25, min(175, int(z["start_tick"]) + shift_t))
        dur = int(z["end_tick"]) - int(z["start_tick"])
        z["warn_tick"] = max(0, st - 15)
        z["start_tick"] = st
        z["end_tick"] = min(230, st + dur)

    # 5. Extra rotating hub blackouts
    blackouts = sc.setdefault("hub_blackouts", [])
    hub_ids = [h["id"] for h in sc["hubs"]]
    used_windows: list[tuple[str, int, int]] = [
        (b["hub_id"], int(b["start_tick"]), int(b["end_tick"])) for b in blackouts
    ]
    for b_idx in range(extra_blackouts):
        # Rotate across hubs deterministically, avoid blacking out all hubs at once
        hid = hub_ids[(b_idx + seed) % len(hub_ids)]
        st = 40 + ((b_idx * 55 + rng.randint(0, 20)) % 145)
        dur = rng.randint(35, 50)
        en = min(225, st + dur)
        # Avoid overlapping with another blackout on same hub
        overlap = any(u_h == hid and not (en < u_s or st > u_e) for u_h, u_s, u_e in used_windows)
        if overlap:
            hid = hub_ids[(b_idx + seed + 1) % len(hub_ids)]
        blackouts.append(
            {
                "id": f"BO_P{b_idx + 1}",
                "hub_id": hid,
                "warn_tick": max(0, st - 15),
                "start_tick": st,
                "end_tick": en,
            }
        )
        used_windows.append((hid, st, en))

    # 6. Recon zone perturbation
    if move_recon:
        for rz in sc.get("recon_zones", []):
            rz["x"] = round(_clamp(float(rz["x"]) + rng.uniform(-110.0, 110.0), 120.0, 880.0), 1)
            rz["y"] = round(_clamp(float(rz["y"]) + rng.uniform(-110.0, 110.0), 120.0, 880.0), 1)

    # 7. Order weights & drop-point jitter
    def _tweak_order(o: dict[str, Any]) -> None:
        o["x"] = round(_clamp(float(o["x"]) + rng.uniform(-drop_jitter, drop_jitter), 35.0, 965.0), 1)
        o["y"] = round(_clamp(float(o["y"]) + rng.uniform(-drop_jitter, drop_jitter), 35.0, 965.0), 1)
        w = float(o["weight"]) * weight_mult
        if rng.random() < heavy_boost_prob and w <= 7.5:
            w = rng.uniform(7.8, 13.5)
        o["weight"] = round(_clamp(w, 0.8, 15.2), 1)

    for o in sc.get("orders", []):
        _tweak_order(o)
    for ho in sc.get("hidden_orders", []):
        _tweak_order(ho)

    # 8. Optional extra order density (145-205 order range like private maps)
    if extra_orders_count > 0 and sc.get("orders"):
        orig_orders = list(sc["orders"])
        for k in range(extra_orders_count):
            tmpl = copy.deepcopy(rng.choice(orig_orders))
            tmpl["id"] = f"OX{k + 1:03d}"
            tmpl["x"] = round(_clamp(float(tmpl["x"]) + rng.uniform(-120.0, 120.0), 40.0, 960.0), 1)
            tmpl["y"] = round(_clamp(float(tmpl["y"]) + rng.uniform(-120.0, 120.0), 40.0, 960.0), 1)
            sp = rng.randint(5, 200)
            span = max(20, int(tmpl["deadline_tick"]) - int(tmpl["spawn_tick"]))
            grace = max(18, int(tmpl["expire_tick"]) - int(tmpl["deadline_tick"]))
            tmpl["spawn_tick"] = sp
            tmpl["deadline_tick"] = min(232, sp + span)
            tmpl["expire_tick"] = min(238, tmpl["deadline_tick"] + grace)
            sc["orders"].append(tmpl)
        sc["orders"].sort(key=lambda o: (o["spawn_tick"], o["id"]))

    return sc


def generate_all() -> tuple[list[Path], list[Path]]:
    TUNE_DIR.mkdir(parents=True, exist_ok=True)
    HOLDOUT_DIR.mkdir(parents=True, exist_ok=True)

    p1 = _load_base("pub_01_valley_ops")
    p2 = _load_base("pub_02_gale_corridor")
    p3 = _load_base("pub_03_cold_chain_surge")
    p4 = _load_base("pub_04_frontier_relay")

    tune_specs = [
        _perturb_scenario(
            p1, "tune_01_tight_budget", "Tune: Tight Budget Valley", 1001,
            budget_abs=800, pad_delta=-1, weight_mult=1.10, drop_jitter=70.0,
            hazard_jitter=65.0, extra_blackouts=1,
        ),
        _perturb_scenario(
            p2, "tune_02_heavy_gale", "Tune: Heavy Cargo Gale", 1002,
            budget_abs=960, pad_delta=-1, weight_mult=1.22, heavy_boost_prob=0.18,
            drop_jitter=75.0, hazard_jitter=60.0, wind_mult=1.15, extra_blackouts=1,
        ),
        _perturb_scenario(
            p3, "tune_03_rotating_blackout", "Tune: Rotating Blackout Surge", 1003,
            budget_abs=860, pad_cap=2, weight_mult=1.12, drop_jitter=65.0,
            hazard_jitter=55.0, extra_blackouts=2, extra_orders_count=20,
        ),
        _perturb_scenario(
            p4, "tune_04_frontier_squeeze", "Tune: Frontier Squeeze", 1004,
            budget_abs=920, pad_delta=-1, weight_mult=1.15, heavy_boost_prob=0.12,
            drop_jitter=60.0, hazard_jitter=60.0, extra_blackouts=1, move_recon=True,
        ),
        _perturb_scenario(
            p2, "tune_05_storm_gauntlet", "Tune: Storm Gauntlet", 1005,
            budget_abs=940, pad_cap=2, weight_mult=1.05, drop_jitter=80.0,
            hazard_jitter=75.0, extra_blackouts=1, extra_storm=True, extra_orders_count=25,
        ),
        _perturb_scenario(
            p4, "tune_06_relay_surge", "Tune: Dense Relay Surge", 1006,
            budget_abs=1000, pad_cap=2, weight_mult=1.18, heavy_boost_prob=0.15,
            drop_jitter=70.0, hazard_jitter=55.0, extra_blackouts=2, extra_orders_count=40,
        ),
    ]

    holdout_specs = [
        _perturb_scenario(
            p1, "hold_01_low_budget_valley", "Holdout: Low Budget Valley", 2001,
            budget_abs=760, pad_delta=-1, weight_mult=1.18, heavy_boost_prob=0.14,
            drop_jitter=85.0, hazard_jitter=70.0, extra_blackouts=1, extra_orders_count=20,
        ),
        _perturb_scenario(
            p2, "hold_02_gale_blackout", "Holdout: Gale Multi-Blackout", 2002,
            budget_abs=900, pad_delta=-1, weight_mult=1.12, drop_jitter=80.0,
            hazard_jitter=70.0, wind_mult=1.20, extra_blackouts=2, move_recon=True,
        ),
        _perturb_scenario(
            p3, "hold_03_cold_heavy", "Holdout: Heavy Cold Chain", 2003,
            budget_abs=880, pad_cap=2, weight_mult=1.25, heavy_boost_prob=0.20,
            drop_jitter=75.0, hazard_jitter=65.0, extra_blackouts=2, extra_orders_count=25,
        ),
        _perturb_scenario(
            p4, "hold_04_deep_frontier", "Holdout: Deep Frontier", 2004,
            budget_abs=920, pad_delta=-1, weight_mult=1.15, drop_jitter=70.0,
            hazard_jitter=65.0, extra_blackouts=2, extra_storm=True, move_recon=True,
            extra_orders_count=25,
        ),
        _perturb_scenario(
            p4, "hold_05_mega_hub_spoke", "Holdout: Heavy Hub-and-Spoke", 2005,
            budget_abs=980, pad_cap=2, weight_mult=1.22, heavy_boost_prob=0.22,
            drop_jitter=85.0, hazard_jitter=70.0, extra_blackouts=1, extra_orders_count=45,
        ),
        _perturb_scenario(
            p2, "hold_06_pad_crisis", "Holdout: Pad Crisis", 2006,
            budget_abs=880, pad_cap=1, weight_mult=1.10, drop_jitter=75.0,
            hazard_jitter=65.0, extra_blackouts=2, extra_orders_count=30,
        ),
    ]

    tune_paths: list[Path] = []
    for sc in tune_specs:
        out = TUNE_DIR / f"{sc['id']}.json"
        out.write_text(json.dumps(sc, indent=2), encoding="utf-8")
        tune_paths.append(out)

    hold_paths: list[Path] = []
    for sc in holdout_specs:
        out = HOLDOUT_DIR / f"{sc['id']}.json"
        out.write_text(json.dumps(sc, indent=2), encoding="utf-8")
        hold_paths.append(out)

    return tune_paths, hold_paths


if __name__ == "__main__":
    tp, hp = generate_all()
    print(f"Generated {len(tp)} tune maps in {TUNE_DIR}")
    print(f"Generated {len(hp)} holdout maps in {HOLDOUT_DIR}")
