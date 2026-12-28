"""Hybrid Best controller for Decode the Storm.

Strategy 4 (`hybrid_best`, lead candidate):
- Combines value-rate scoring (priority, freshness, on-time SLA cliff, early bonus,
  energy efficiency, return-hub continuity) with multi-order batch routing
  (multi-seed cheapest insertion + 2-opt + priority/deadline ordering) on strict
  exact-physics battery safety.
- Incorporates pre-charge lookahead (wait up to 4-5 ticks on open pads when doing
  so unlocks a >1.18x higher-rate trip or multi-order batch) and `zone_fleet`-style
  10-tick dynamic hub-sector rebalancing with blackout-safe ONLINE return affinity
  (kept via controlled ablations; `auction` and `relay` additions were tested and
  rejected after regressing tuning scores).
- Stateless budget-knapsack fleet draft adapting to budget, charge pads, frontier
  coverage geometry, and initial recon zones.
- Proactive recon zone scanning (passive piggyback + dedicated fast Scout sweeps).
- Pad-aware and blackout-aware charging plus continuous airborne hard safety guard.
"""

from __future__ import annotations

import math
from typing import Any

from skyfleet.helpers import (
    CHARGE_RATE_PER_TICK,
    DELIVERY_RADIUS,
    DIST_DRAIN_COEFF,
    DRONE_SPECS,
    HUB_DOCK_RADIUS,
    NFZ_EXTRA_DRAIN,
    NFZ_SPEED_MULT,
    PERISHABLE_MIN_FRESHNESS,
    STORM_BATTERY_MULT,
    STORM_SPEED_MULT,
    STORM_WIND_COUPLING,
    WEIGHT_DRAIN_COEFF,
    WIND_DRIFT_FACTOR,
    WORK_WEIGHT_FLOOR,
    distance,
    in_nfz,
    in_storm,
    intersects_nfz,
    intersects_storm,
    segment_intersects_circle,
)

PRIORITY_WEIGHT = {"CRITICAL": 4.0, "URGENT": 2.0, "STANDARD": 1.0}
MAP_SIZE = 1000.0
HUB_AIM_R = HUB_DOCK_RADIUS - 1.5
DELIV_AIM_R = DELIVERY_RADIUS - 1.5


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _build_env_tables(
    state: dict[str, Any], horizon: int = 56
) -> tuple[list[tuple[float, float]], list[list[dict[str, Any]]], list[list[dict[str, Any]]], list[dict[str, float]]]:
    cur_tick = int(state["tick"])
    wind0 = state["wind"]
    forecast = state["wind_forecast"]

    winds: list[tuple[float, float]] = []
    wx, wy = float(wind0["vx"]), float(wind0["vy"])
    fc_idx = 0
    fc_len = len(forecast)
    for k in range(horizon + 1):
        t = cur_tick + k
        while fc_idx < fc_len and forecast[fc_idx]["tick"] <= t:
            wx = float(forecast[fc_idx]["vx"])
            wy = float(forecast[fc_idx]["vy"])
            fc_idx += 1
        winds.append((wx, wy))

    cur_storms: list[dict[str, float]] = []
    swept: list[dict[str, float]] = []
    for s in state["storms"]:
        rad = float(s["radius"])
        target_r = float(s.get("target_radius", rad))
        rf = max(rad, target_r) if s.get("surge_status", "CALM") in ("WARNING", "SURGE") else rad
        cur_storms.append({
            "x": float(s["x"]), "y": float(s["y"]),
            "vx": float(s["vx"]), "vy": float(s["vy"]),
            "r0": rad, "rf": rf,
        })
        swept.append({"x": float(s["x"]), "y": float(s["y"]), "r": rf + 42.0})

    storm_table: list[list[dict[str, Any]]] = []
    for k in range(horizon + 1):
        if k > 0:
            wkx, wky = winds[k]
            for s in cur_storms:
                nx = s["x"] + s["vx"] + STORM_WIND_COUPLING * wkx
                ny = s["y"] + s["vy"] + STORM_WIND_COUPLING * wky
                if nx < 0.0:
                    nx = -nx
                    if s["vx"] < 0.0:
                        s["vx"] = -s["vx"]
                elif nx > MAP_SIZE:
                    nx = 2.0 * MAP_SIZE - nx
                    if s["vx"] > 0.0:
                        s["vx"] = -s["vx"]
                if ny < 0.0:
                    ny = -ny
                    if s["vy"] < 0.0:
                        s["vy"] = -s["vy"]
                elif ny > MAP_SIZE:
                    ny = 2.0 * MAP_SIZE - ny
                    if s["vy"] > 0.0:
                        s["vy"] = -s["vy"]
                s["x"] = _clamp(nx, 0.0, MAP_SIZE)
                s["y"] = _clamp(ny, 0.0, MAP_SIZE)
        pad = 1.5 if k == 0 else 2.8
        storm_table.append([
            {"x": s["x"], "y": s["y"], "radius": (s["r0"] if k == 0 else s["rf"]) + pad}
            for s in cur_storms
        ])

    raw_nfzs = state["no_fly_zones"]
    nfz_table: list[list[dict[str, Any]]] = []
    for k in range(horizon + 1):
        t = cur_tick + k
        pad = 2.0 if k == 0 else 3.2
        # Pre-avoid WARNING NFZs activating within 3 ticks so drones never get ambushed inside a newly active NFZ
        nfz_table.append([
            {"x": float(z["x"]), "y": float(z["y"]), "radius": float(z["radius"]) + pad, "status": "ACTIVE"}
            for z in raw_nfzs
            if (z["start_tick"] - 3) <= t <= z["end_tick"]
        ])

    for z in raw_nfzs:
        swept.append({"x": float(z["x"]), "y": float(z["y"]), "r": float(z["radius"]) + 15.0})

    return winds, storm_table, nfz_table, swept


def _edge_point(sx: float, sy: float, gx: float, gy: float, stop_r: float) -> tuple[float, float]:
    d = distance(sx, sy, gx, gy)
    if d <= stop_r or d <= 1e-6:
        return sx, sy
    ratio = (d - stop_r) / d
    return sx + (gx - sx) * ratio, sy + (gy - sy) * ratio


def _sim_one_move(
    sx: float, sy: float, tx: float, ty: float, dclass: str, payload_w: float,
    wx: float, wy: float, storms: list[dict[str, Any]], nfzs: list[dict[str, Any]],
) -> tuple[float, float, float, bool, bool]:
    spec = DRONE_SPECS[dclass]
    eff_speed = spec["max_speed"] * (STORM_SPEED_MULT if in_storm(sx, sy, storms) else 1.0) * (NFZ_SPEED_MULT if in_nfz(sx, sy, nfzs) else 1.0)
    dx, dy = tx - sx, ty - sy
    d = math.hypot(dx, dy)
    if d > 1e-6:
        step_len = min(d, eff_speed)
        mdx = (dx / d) * step_len + WIND_DRIFT_FACTOR * wx
        mdy = (dy / d) * step_len + WIND_DRIFT_FACTOR * wy
    else:
        mdx = WIND_DRIFT_FACTOR * wx
        mdy = WIND_DRIFT_FACTOR * wy
    nx = _clamp(sx + mdx, 0.0, MAP_SIZE)
    ny = _clamp(sy + mdy, 0.0, MAP_SIZE)
    actual_d = math.hypot(nx - sx, ny - sy)
    hit_storm = intersects_storm(sx, sy, nx, ny, storms)
    hit_nfz = intersects_nfz(sx, sy, nx, ny, nfzs)
    drain = (spec["base_drain"] + DIST_DRAIN_COEFF * actual_d + WEIGHT_DRAIN_COEFF * payload_w) * (
        STORM_BATTERY_MULT if hit_storm else 1.0
    )
    if hit_nfz:
        drain += NFZ_EXTRA_DRAIN
    return nx, ny, drain, hit_storm, hit_nfz


def _choose_steering_target(
    sx: float, sy: float, gx: float, gy: float, stop_r: float, dclass: str, payload_w: float,
    wx: float, wy: float, storms: list[dict[str, Any]], nfzs: list[dict[str, Any]], avoid_storms: bool = True,
) -> tuple[float, float, float, float, float, bool, bool]:
    spec = DRONE_SPECS[dclass]
    storm_s = in_storm(sx, sy, storms)
    nfz_s = in_nfz(sx, sy, nfzs)
    eff_speed = spec["max_speed"] * (STORM_SPEED_MULT if storm_s else 1.0) * (NFZ_SPEED_MULT if nfz_s else 1.0)
    avoidable_storms = [s for s in storms if distance(gx, gy, s["x"], s["y"]) > s["radius"] - stop_r + 2.0] if (avoid_storms and not storm_s) else []

    px, py = _edge_point(sx, sy, gx, gy, stop_r)
    w_dx, w_dy = WIND_DRIFT_FACTOR * wx, WIND_DRIFT_FACTOR * wy
    raw_dx, raw_dy = px - sx - w_dx, py - sy - w_dy
    raw_d = math.hypot(raw_dx, raw_dy)

    candidates: list[tuple[float, float]] = []
    if raw_d <= eff_speed:
        candidates.append((_clamp(px - w_dx, 0.0, MAP_SIZE), _clamp(py - w_dy, 0.0, MAP_SIZE)))
    if raw_d > 1e-6:
        dist_p = max(1e-6, distance(sx, sy, px, py))
        ux, uy = (px - sx) / dist_p, (py - sy) / dist_p
        w_par = w_dx * ux + w_dy * uy
        w_px, w_py = w_dx - w_par * ux, w_dy - w_par * uy
        w_p2 = w_px * w_px + w_py * w_py
        if w_p2 < eff_speed * eff_speed * 0.85:
            fwd = math.sqrt(eff_speed * eff_speed - w_p2)
            candidates.append((_clamp(sx + fwd * ux - w_px, 0.0, MAP_SIZE), _clamp(sy + fwd * uy - w_py, 0.0, MAP_SIZE)))
        aim_d = min(raw_d, eff_speed)
        candidates.append((_clamp(sx + (raw_dx / raw_d) * aim_d, 0.0, MAP_SIZE), _clamp(sy + (raw_dy / raw_d) * aim_d, 0.0, MAP_SIZE)))
    candidates.append((_clamp(px, 0.0, MAP_SIZE), _clamp(py, 0.0, MAP_SIZE)))

    best_eval: tuple[float, float, float, float, float, float, bool, bool] | None = None
    for idx, (tx, ty) in enumerate(candidates):
        nx, ny, drain, h_storm, h_nfz = _sim_one_move(sx, sy, tx, ty, dclass, payload_w, wx, wy, storms, nfzs)
        h_av = intersects_storm(sx, sy, nx, ny, avoidable_storms) if avoidable_storms else False
        rem = max(0.0, distance(nx, ny, gx, gy) - stop_r)
        if idx == 0 and not h_nfz and not h_av and rem <= 0.5:
            return tx, ty, nx, ny, drain, h_storm, h_nfz
        score = (10000.0 if h_nfz else 0.0) + (180.0 if h_av else 0.0) + rem + 2.2 * drain
        if best_eval is None or score < best_eval[0]:
            best_eval = (score, tx, ty, nx, ny, drain, h_storm, h_nfz)

    if best_eval is not None and (best_eval[7] or (avoidable_storms and intersects_storm(sx, sy, best_eval[3], best_eval[4], avoidable_storms))):
        base_ang = math.atan2(py - sy, px - sx) if distance(sx, sy, px, py) > 1e-6 else 0.0
        step_r = min(eff_speed, max(12.0, distance(sx, sy, px, py)))
        for ang_off in (0.25, -0.25, 0.55, -0.55, 0.90, -0.90, 1.30, -1.30, 1.80, -1.80, 2.40, -2.40, 3.14):
            a = base_ang + ang_off
            tx = _clamp(sx + math.cos(a) * step_r, 0.0, MAP_SIZE)
            ty = _clamp(sy + math.sin(a) * step_r, 0.0, MAP_SIZE)
            nx, ny, drain, h_storm, h_nfz = _sim_one_move(sx, sy, tx, ty, dclass, payload_w, wx, wy, storms, nfzs)
            h_av = intersects_storm(sx, sy, nx, ny, avoidable_storms) if avoidable_storms else False
            rem = max(0.0, distance(nx, ny, gx, gy) - stop_r)
            score = (10000.0 if h_nfz else 0.0) + (180.0 if h_av else 0.0) + rem + 2.2 * drain
            if score < best_eval[0]:
                best_eval = (score, tx, ty, nx, ny, drain, h_storm, h_nfz)

    assert best_eval is not None
    return best_eval[1], best_eval[2], best_eval[3], best_eval[4], best_eval[5], best_eval[6], best_eval[7]


def _corridor_clear(
    sx: float, sy: float, gx: float, gy: float, swept: list[dict[str, float]],
    storm_table: list[list[dict[str, Any]]] | None = None,
    nfz_table: list[list[dict[str, Any]]] | None = None,
    k0: int = 0, k1: int = 0,
) -> bool:
    for c in swept:
        if segment_intersects_circle(sx, sy, gx, gy, c["x"], c["y"], c["r"]):
            return False
    # For longer/future legs where storms can drift beyond tick-0 swept radius, verify future storm & NFZ tables
    if storm_table is not None and k1 >= 12:
        h_max = len(storm_table) - 1
        i0 = k0 if k0 <= h_max else h_max
        i1 = k1 if k1 <= h_max else h_max
        im = (i0 + i1) // 2
        for ki in (i0, im, i1):
            for s in storm_table[ki]:
                if segment_intersects_circle(sx, sy, gx, gy, s["x"], s["y"], s["radius"] + 5.0):
                    return False
    if nfz_table is not None:
        h_max = len(nfz_table) - 1
        i0 = k0 if k0 <= h_max else h_max
        i1 = k1 if k1 <= h_max else h_max
        im = (i0 + i1) // 2
        for ki in (i0, im, i1):
            for z in nfz_table[ki]:
                if segment_intersects_circle(sx, sy, gx, gy, z["x"], z["y"], z["radius"] + 10.0):
                    return False
    return True


def _eval_leg(
    sx: float, sy: float, gx: float, gy: float, stop_r: float, dclass: str, payload_w: float,
    start_offset: int, cur_tick: int, max_ticks: int,
    winds: list[tuple[float, float]], storm_table: list[list[dict[str, Any]]],
    nfz_table: list[list[dict[str, Any]]], swept: list[dict[str, float]],
    avoid_storms: bool = True, max_steps: int = 44,
) -> tuple[bool, int, float, float, float, int]:
    dist_full = distance(sx, sy, gx, gy)
    if dist_full <= stop_r:
        return True, 0, 0.0, sx, sy, 0
    px, py = _edge_point(sx, sy, gx, gy, stop_r)
    spec = DRONE_SPECS[dclass]
    ms = spec["max_speed"]
    est_t = max(1, math.ceil(max(0.0, dist_full - stop_r) / ms))
    if _corridor_clear(sx, sy, px, py, swept, storm_table, nfz_table, start_offset, start_offset + est_t):
        h_max = len(winds) - 1
        wx, wy = winds[start_offset if start_offset <= h_max else h_max]
        travel_d = max(0.0, dist_full - stop_r)
        ux, uy = (px - sx) / max(1e-6, travel_d), (py - sy) / max(1e-6, travel_d)
        wdx, wdy = WIND_DRIFT_FACTOR * wx, WIND_DRIFT_FACTOR * wy
        w_par = wdx * ux + wdy * uy
        w_perp2 = max(0.0, wdx * wdx + wdy * wdy - w_par * w_par)
        v_along = max(4.0, math.sqrt(max(1.0, ms * ms - w_perp2)) + w_par)
        ticks = max(1, math.ceil(travel_d / v_along))
        if cur_tick + start_offset + ticks - 1 >= max_ticks or ticks > max_steps:
            return False, ticks, 9999.0, px, py, 0
        drain = ticks * (spec["base_drain"] + WEIGHT_DRAIN_COEFF * payload_w) + DIST_DRAIN_COEFF * travel_d * 1.03
        return True, ticks, drain, px, py, 0

    cx, cy = sx, sy
    total_drain = 0.0
    nfz_hits = 0
    h_max = len(winds) - 1
    for step in range(1, max_steps + 1):
        k = start_offset + step - 1
        if cur_tick + k >= max_ticks:
            return False, step, total_drain, cx, cy, nfz_hits
        ki = k if k <= h_max else h_max
        wx, wy = winds[ki]
        _, _, nx, ny, drain, _, h_nfz = _choose_steering_target(
            cx, cy, gx, gy, stop_r, dclass, payload_w, wx, wy, storm_table[ki], nfz_table[ki], avoid_storms=avoid_storms
        )
        total_drain += drain
        if h_nfz:
            nfz_hits += 1
        cx, cy = nx, ny
        if distance(cx, cy, gx, gy) <= stop_r + 0.5:
            return True, step, total_drain, cx, cy, nfz_hits
    return False, max_steps, total_drain, cx, cy, nfz_hits


def _hub_powered_at(hub_id: str, target_tick: int, blackouts: list[dict[str, Any]]) -> bool:
    for b in blackouts:
        if b["hub_id"] == hub_id and b["start_tick"] <= target_tick <= b["end_tick"]:
            return False
    return True


def _safety_margin(dclass: str, leg_drain: float, near_storm: bool = False) -> float:
    max_bat = float(DRONE_SPECS[dclass]["max_battery"])
    return max(8.0, 0.08 * max_bat + 0.10 * leg_drain) + (5.5 if near_storm else 0.0)


def _order_score_value(order: dict[str, Any], deliv_tick: int, first_load_tick: int) -> float:
    if deliv_tick > int(order["expire_tick"]):
        return 0.0
    pw = PRIORITY_WEIGHT.get(order["priority"], 1.0)
    raw = float(order["base_reward"]) * pw
    if order.get("perishable", False) and float(order.get("decay_rate", 0.0)) > 0.0:
        transit = max(0, deliv_tick - first_load_tick)
        fresh = max(PERISHABLE_MIN_FRESHNESS, min(1.0, 1.0 - float(order["decay_rate"]) * transit))
    else:
        fresh = 1.0
    fv = raw * fresh
    if deliv_tick <= int(order["deadline_tick"]):
        pts = 700.0 * fv
        if order["priority"] in ("CRITICAL", "URGENT"):
            span = max(1, int(order["deadline_tick"]) - int(order.get("spawn_tick") or 0))
            slack = max(0.0, min(1.0, (int(order["deadline_tick"]) - deliv_tick) / span))
            pts += 60.0 * fv * slack
        return pts
    return 225.0 * fv


def _route_geom_length(sx: float, sy: float, seq: list[dict[str, Any]], hubs: list[dict[str, Any]]) -> float:
    tot = 0.0
    cx, cy = sx, sy
    for o in seq:
        tot += distance(cx, cy, o["x"], o["y"])
        cx, cy = o["x"], o["y"]
    if hubs:
        tot += min(distance(cx, cy, h["x"], h["y"]) for h in hubs)
    return tot


def _two_opt_sequence(sx: float, sy: float, seq: list[dict[str, Any]], hubs: list[dict[str, Any]]) -> list[dict[str, Any]]:
    n = len(seq)
    if n <= 2:
        if n == 2:
            d0 = _route_geom_length(sx, sy, seq, hubs)
            alt = [seq[1], seq[0]]
            if _route_geom_length(sx, sy, alt, hubs) + 1e-6 < d0:
                return alt
        return list(seq)
    best = list(seq)
    best_len = _route_geom_length(sx, sy, best, hubs)
    improved = True
    while improved:
        improved = False
        for i in range(n - 1):
            for j in range(i + 1, n):
                cand = best[:i] + best[i : j + 1][::-1] + best[j + 1 :]
                clen = _route_geom_length(sx, sy, cand, hubs)
                if clen + 1e-6 < best_len:
                    best = cand
                    best_len = clen
                    improved = True
                    break
            if improved:
                break
    return best


def _map_frontier_score(hubs: list[dict[str, Any]]) -> float:
    """Stateless geometric spread check: max distance from 5x5 map grid to nearest hub."""
    worst = 0.0
    for gx in (100.0, 300.0, 500.0, 700.0, 900.0):
        for gy in (100.0, 300.0, 500.0, 700.0, 900.0):
            d = min(distance(gx, gy, h["x"], h["y"]) for h in hubs)
            if d > worst:
                worst = d
    return worst


class SkyFleetController:
    """Hybrid value-rate + multi-order batch router with recon, pad & blackout mastery."""

    def __init__(self, config: dict[str, Any]) -> None:
        self.config = config
        self.max_ticks = int(config.get("max_ticks", 240))
        self.planned_order_seq: dict[str, list[str]] = {}
        self.recon_assignment: dict[str, str] = {}
        self.drone_sector: dict[str, str] = {}

    def select_fleet(self, config: dict[str, Any]) -> list[dict[str, str]] | None:
        """Stateless budget-knapsack fleet draft adapting to budget, pads, frontier spread, and recon."""
        budget = int(config["fleet_budget"])
        max_size = int(config["max_fleet_size"])
        hubs = sorted(config["hubs"], key=lambda h: (-int(h["charge_pads"]), h["id"]))
        if not hubs:
            return None

        c_s = int(DRONE_SPECS["SCOUT"]["cost"])
        c_r = int(DRONE_SPECS["RUNNER"]["cost"])
        c_h = int(DRONE_SPECS["HEAVY"]["cost"])

        total_pads = sum(int(h["charge_pads"]) for h in hubs)
        recons = config.get("initial_recon_zones", [])
        frontier_dist = _map_frontier_score(hubs)
        is_frontier = frontier_dist > 495.0
        pad_tight = total_pads <= max(4, len(hubs) + 1)

        min_h = 2 if budget >= 750 else (1 if budget >= 450 else 0)
        max_h = min(3 if (is_frontier or budget >= 1020) else 2, budget // c_h)
        min_r = 2 if budget >= 680 else 1
        min_s = 3 if (not is_frontier and not pad_tight and budget >= 840) else (2 if budget >= 740 else 1)
        max_s = 4 if is_frontier else 5

        best_combo: tuple[float, int, int, int] | None = None
        for nh in range(min_h, max_h + 1):
            for nr in range(min_r, max_size - nh + 1):
                rem = budget - nh * c_h - nr * c_r
                if rem < 0:
                    break
                ns = min(max_s, max_size - nh - nr, rem // c_s)
                if ns < min_s:
                    continue
                n_tot = nh + nr + ns
                cost = nh * c_h + nr * c_r + ns * c_s
                w_s = 1.00 if (is_frontier or pad_tight) else 1.16
                w_r = 1.40 if (is_frontier or pad_tight) else 1.30
                w_h = 1.54 if (is_frontier or pad_tight) else 1.38
                h_eff = min(nh, 2) * w_h + max(0, nh - 2) * (w_h * (0.94 if (is_frontier or pad_tight) else 0.80))
                pad_overflow = max(0, n_tot - int(total_pads * 1.85))
                score = h_eff + nr * w_r + ns * w_s + 0.004 * cost - 0.14 * pad_overflow
                if recons and ns >= 2:
                    score += 0.18
                cand = (round(score, 6), n_tot, nr, nh)
                if best_combo is None or cand > best_combo:
                    best_combo = cand

        if best_combo is None:
            return [{"drone_class": "RUNNER", "home_hub": hubs[0]["id"]}]

        _, n_tot, nr, nh = best_combo
        ns = n_tot - nh - nr

        recon_hub_id = None
        if recons:
            rz0 = min(recons, key=lambda r: (int(r["active_tick"]), r["id"]))
            recon_hub_id = min(hubs, key=lambda h: (distance(h["x"], h["y"], rz0["x"], rz0["y"]), h["id"]))["id"]

        # HEAVY first, then RUNNER, then SCOUT
        classes = ["HEAVY"] * nh + ["RUNNER"] * nr + ["SCOUT"] * ns
        draft: list[dict[str, str]] = []
        hub_counts: dict[str, int] = {h["id"]: 0 for h in hubs}
        for dclass in classes:
            if dclass == "SCOUT" and recon_hub_id is not None and not any(
                x["drone_class"] == "SCOUT" and x["home_hub"] == recon_hub_id for x in draft
            ):
                chosen_h = recon_hub_id
            else:
                chosen_h = min(
                    hubs,
                    key=lambda h: (hub_counts[h["id"]] / max(1, int(h["charge_pads"])), hub_counts[h["id"]], h["id"]),
                )["id"]
            hub_counts[chosen_h] += 1
            draft.append({"drone_class": dclass, "home_hub": chosen_h})
        return draft

    def _best_return_hub(
        self, sx: float, sy: float, dclass: str, payload_w: float, start_offset: int, cur_tick: int,
        hubs: list[dict[str, Any]], winds: list[tuple[float, float]],
        storm_table: list[list[dict[str, Any]]], nfz_table: list[list[dict[str, Any]]],
        swept: list[dict[str, float]], blackouts: list[dict[str, Any]], require_power: bool = True,
    ) -> tuple[dict[str, Any] | None, int, float, int, bool]:
        ranked_hubs = sorted(hubs, key=lambda h: (distance(sx, sy, h["x"], h["y"]), h["id"]))
        best: tuple[float, int, float, int, bool, dict[str, Any]] | None = None
        for h in ranked_hubs:
            ok, ticks, drain, _, _, nh = _eval_leg(
                sx, sy, h["x"], h["y"], HUB_AIM_R, dclass, payload_w,
                start_offset, cur_tick, self.max_ticks + 50, winds, storm_table, nfz_table, swept,
                avoid_storms=True, max_steps=38,
            )
            av = True
            if not ok or nh > 0 or not _corridor_clear(sx, sy, h["x"], h["y"], swept):
                ok_d, ticks_d, drain_d, _, _, nh_d = _eval_leg(
                    sx, sy, h["x"], h["y"], HUB_AIM_R, dclass, payload_w,
                    start_offset, cur_tick, self.max_ticks + 50, winds, storm_table, nfz_table, swept,
                    avoid_storms=False, max_steps=38,
                )
                if ok_d and (not ok or (nh_d <= nh and drain_d + 0.5 < drain)):
                    ok, ticks, drain, nh, av = ok_d, ticks_d, drain_d, nh_d, False
            if not ok:
                continue
            arr_t = cur_tick + start_offset + ticks
            if require_power and not _hub_powered_at(h["id"], arr_t, blackouts):
                continue
            cost_key = drain + 45.0 * nh
            if best is None or cost_key < best[0]:
                best = (cost_key, ticks, drain, nh, av, h)
                if ticks == 0:
                    return h, 0, 0.0, 0, True
        if best is None:
            return None, 999, 9999.0, 0, True
        return best[5], best[1], best[2], best[3], best[4]

    def _eval_batch_route(
        self, sx: float, sy: float, seq: list[dict[str, Any]], dclass: str, bat: float,
        start_offset: int, cur_tick: int, hubs: list[dict[str, Any]], hub_map: dict[str, dict[str, Any]],
        hub_wait_counts: dict[str, int], winds: list[tuple[float, float]],
        storm_table: list[list[dict[str, Any]]], nfz_table: list[list[dict[str, Any]]],
        swept: list[dict[str, float]], blackouts: list[dict[str, Any]],
        recon_zones: list[dict[str, Any]], already_loaded: bool = False,
    ) -> tuple[bool, float, float, int, float, float, dict[str, Any] | None]:
        cx, cy = sx, sy
        rem_w = sum(float(o["weight"]) for o in seq)
        t_off = start_offset
        tot_drain = 0.0
        tot_pts = 0.0
        tot_work = 0.0
        any_storm = False
        sr = float(DRONE_SPECS[dclass]["sensor_radius"]) - 4.0
        scanned_rz: set[str] = set()

        for o in seq:
            if not _corridor_clear(cx, cy, o["x"], o["y"], swept):
                any_storm = True
            ok, t_leg, d_leg, nx, ny, nh = _eval_leg(
                cx, cy, o["x"], o["y"], DELIV_AIM_R, dclass, rem_w,
                t_off, cur_tick, self.max_ticks, winds, storm_table, nfz_table, swept,
                avoid_storms=True, max_steps=34,
            )
            if not ok or nh > 0:
                return False, 0.0, 9999.0, 999, -1.0, 9999.0, None
            deliv_t = cur_tick + t_off + t_leg
            if deliv_t > min(self.max_ticks - 1, int(o["expire_tick"])):
                return False, 0.0, 9999.0, 999, -1.0, 9999.0, None
            flt = int(o["first_loaded_tick"]) if (already_loaded and o.get("first_loaded_tick") is not None) else cur_tick
            pts = _order_score_value(o, deliv_t, flt)
            if pts <= 0.0:
                return False, 0.0, 9999.0, 999, -1.0, 9999.0, None

            slack = int(o["deadline_tick"]) - deliv_t
            if 0 <= slack <= 9 and o["priority"] in ("CRITICAL", "URGENT"):
                pts *= 1.15

            ow = float(o["weight"])
            if dclass == "HEAVY" and ow > 7.5:
                pts *= 1.24
            elif dclass == "RUNNER" and 4.0 < ow <= 7.5:
                pts *= 1.10

            for rz in recon_zones:
                if rz["id"] not in scanned_rz and cur_tick + t_off <= int(rz["expire_tick"]):
                    if segment_intersects_circle(cx, cy, nx, ny, rz["x"], rz["y"], sr):
                        scanned_rz.add(rz["id"])
                        pts += 120000.0 * int(rz.get("hidden_order_count", 4))

            tot_pts += pts
            oh = hub_map[o["origin_hub_id"]]
            tot_work += (ow + WORK_WEIGHT_FLOOR) * distance(oh["x"], oh["y"], o["x"], o["y"])
            tot_drain += d_leg + 0.8
            rem_w = max(0.0, rem_w - ow)
            t_off += t_leg + 1
            cx, cy = nx, ny

        rh, t_ret, d_ret, nh_ret, _ = self._best_return_hub(
            cx, cy, dclass, 0.0, t_off, cur_tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True
        )
        if rh is None or nh_ret > 0:
            return False, 0.0, 9999.0, 999, -1.0, 9999.0, None

        for rz in recon_zones:
            if rz["id"] not in scanned_rz and cur_tick + t_off <= int(rz["expire_tick"]):
                if segment_intersects_circle(cx, cy, rh["x"], rh["y"], rz["x"], rz["y"], sr):
                    scanned_rz.add(rz["id"])
                    tot_pts += 120000.0 * int(rz.get("hidden_order_count", 4))

        tot_drain += d_ret
        tot_ticks = (t_off - start_offset) + t_ret + (0 if already_loaded else 1)
        margin_mult = 0.85 if already_loaded else 1.0
        req_bat = tot_drain + _safety_margin(dclass, tot_drain, near_storm=any_storm) * margin_mult
        eff_ratio = tot_work / max(1.0, tot_drain)
        cont_bonus = 18000.0 if hub_wait_counts.get(rh["id"], 0) >= 2 else 0.0
        total_val = tot_pts + 1900.0 * eff_ratio * len(seq) + cont_bonus
        cycle_ticks = tot_ticks + 0.48 * (tot_drain / CHARGE_RATE_PER_TICK)
        rate = total_val / max(1.0, cycle_ticks)
        if bat < req_bat:
            return False, total_val, tot_drain, tot_ticks, -1.0, req_bat, rh
        return True, total_val, tot_drain, tot_ticks, rate, req_bat, rh

    def _build_best_trip(
        self, drone: dict[str, Any], local: list[dict[str, Any]], cur_tick: int,
        hubs: list[dict[str, Any]], hub_map: dict[str, dict[str, Any]], hub_wait_counts: dict[str, int],
        winds: list[tuple[float, float]], storm_table: list[list[dict[str, Any]]],
        nfz_table: list[list[dict[str, Any]]], swept: list[dict[str, float]],
        blackouts: list[dict[str, Any]], recon_zones: list[dict[str, Any]], pads_free: bool = False,
    ) -> tuple[list[dict[str, Any]], float, bool]:
        dx, dy = float(drone["x"]), float(drone["y"])
        dclass = drone["drone_class"]
        bat = float(drone["battery"])
        max_bat = float(drone["max_battery"])
        max_pl = float(drone["max_payload"])
        ms = float(drone["max_speed"])

        max_batch = 4 if dclass == "HEAVY" else (3 if dclass == "RUNNER" else 2)

        def _seed_key(o: dict[str, Any]) -> tuple[float, str]:
            d = max(1.0, distance(dx, dy, o["x"], o["y"]) - DELIV_AIM_R)
            t_est = max(1, math.ceil(d / ms))
            val = _order_score_value(o, cur_tick + 1 + t_est, cur_tick)
            ow = float(o["weight"])
            if dclass == "HEAVY" and ow > 7.5:
                val *= 1.25
            return -(val / (2.0 * t_est + 6.0)), o["id"]

        ranked = sorted(local, key=_seed_key)
        quick_rates = [-_seed_key(o)[0] for o in ranked[:12]]
        opp_rate = max(900.0, 0.25 * quick_rates[len(quick_rates) // 2]) if quick_rates else 2000.0

        best_batch: list[dict[str, Any]] = []
        best_rate = -1.0
        best_wait_rate = -1.0

        for seed in ranked[:6]:
            ok, val0, dr0, tk0, rate0, req0, _ = self._eval_batch_route(
                dx, dy, [seed], dclass, bat, 1, cur_tick, hubs, hub_map, hub_wait_counts,
                winds, storm_table, nfz_table, swept, blackouts, recon_zones,
            )
            if not ok:
                if pads_free and req0 <= max_bat and val0 > 0.0:
                    wt = max(1, math.ceil((req0 - bat) / CHARGE_RATE_PER_TICK))
                    if wt <= 5 and cur_tick + wt + tk0 <= self.max_ticks - 1:
                        wr = val0 / max(1.0, tk0 + wt + 0.48 * (dr0 / CHARGE_RATE_PER_TICK))
                        if wr > best_wait_rate:
                            best_wait_rate = wr
                continue
            cur_seq = [seed]
            cur_val = val0
            cur_dr = dr0
            cur_cyc = tk0 + 0.48 * (dr0 / CHARGE_RATE_PER_TICK)
            cur_rate = rate0
            cur_obj = cur_val - opp_rate * cur_cyc
            cur_w = float(seed["weight"])
            used_ids = {seed["id"]}

            while len(cur_seq) < max_batch:
                cands = [
                    o for o in ranked[:24]
                    if o["id"] not in used_ids and cur_w + float(o["weight"]) <= max_pl + 1e-6
                ]
                if not cands:
                    break
                # Value-weighted proximity: prioritize nearby CRITICAL/URGENT orders as batch partners
                cands.sort(
                    key=lambda o: (
                        min(distance(o["x"], o["y"], s["x"], s["y"]) for s in cur_seq)
                        / (0.65 + 0.35 * PRIORITY_WEIGHT.get(o["priority"], 1.0)),
                        o["id"],
                    )
                )
                best_ins: tuple[float, float, float, float, float, list[dict[str, Any]], dict[str, Any]] | None = None
                for cand in cands[:5]:
                    best_pos_seq = None
                    best_pos_len = 1e18
                    for pos in range(len(cur_seq) + 1):
                        trial = cur_seq[:pos] + [cand] + cur_seq[pos:]
                        tlen = _route_geom_length(dx, dy, trial, hubs)
                        if tlen < best_pos_len:
                            best_pos_len = tlen
                            best_pos_seq = trial
                    if best_pos_seq is None:
                        continue
                    refined = _two_opt_sequence(dx, dy, best_pos_seq, hubs)
                    variants = [refined]
                    pr_sorted = sorted(
                        refined,
                        key=lambda o: (-PRIORITY_WEIGHT.get(o["priority"], 1.0), int(o["deadline_tick"]), o["id"]),
                    )
                    if [x["id"] for x in pr_sorted] != [x["id"] for x in refined]:
                        variants.append(pr_sorted)

                    for var in variants:
                        ok2, val2, dr2, tk2, rate2, req2, _ = self._eval_batch_route(
                            dx, dy, var, dclass, bat, 1, cur_tick, hubs, hub_map, hub_wait_counts,
                            winds, storm_table, nfz_table, swept, blackouts, recon_zones,
                        )
                        if ok2:
                            cyc2 = tk2 + 0.48 * (dr2 / CHARGE_RATE_PER_TICK)
                            obj2 = val2 - opp_rate * cyc2
                            if obj2 > cur_obj:
                                if best_ins is None or obj2 > best_ins[0]:
                                    best_ins = (obj2, val2, dr2, cyc2, rate2, var, cand)
                        elif pads_free and req2 <= max_bat and val2 > 0.0:
                            wt = max(1, math.ceil((req2 - bat) / CHARGE_RATE_PER_TICK))
                            if wt <= 4 and cur_tick + wt + tk2 <= self.max_ticks - 1:
                                wr = (val2 / max(1.0, tk2 + wt + 0.48 * (dr2 / CHARGE_RATE_PER_TICK))) * (1.0 + 0.05 * (len(var) - 1))
                                if wr > best_wait_rate:
                                    best_wait_rate = wr

                if best_ins is None:
                    break
                cur_obj, cur_val, cur_dr, cur_cyc, cur_rate, cur_seq, added = best_ins
                cur_w += float(added["weight"])
                used_ids.add(added["id"])

            eff_score = cur_rate * (1.0 + 0.05 * (len(cur_seq) - 1))
            if eff_score > best_rate:
                best_rate = eff_score
                best_batch = cur_seq

        should_chg = pads_free and (best_wait_rate > best_rate * 1.18) and (best_wait_rate > 0.0)
        return best_batch, best_rate, should_chg

    def _safe_move(
        self, drone: dict[str, Any], gx: float, gy: float, stop_r: float,
        winds: list[tuple[float, float]], storm_table: list[list[dict[str, Any]]],
        nfz_table: list[list[dict[str, Any]]], label: str, avoid_storms: bool = True,
    ) -> dict[str, Any]:
        wx, wy = winds[0]
        tx, ty, _, _, drain, _, _ = _choose_steering_target(
            float(drone["x"]), float(drone["y"]), gx, gy, stop_r,
            drone["drone_class"], float(drone["payload_weight"]),
            wx, wy, storm_table[0], nfz_table[0], avoid_storms=avoid_storms,
        )
        bat = float(drone["battery"])
        if bat < drain + 0.05 and avoid_storms:
            tx2, ty2, _, _, drain2, _, h_nfz2 = _choose_steering_target(
                float(drone["x"]), float(drone["y"]), gx, gy, stop_r,
                drone["drone_class"], float(drone["payload_weight"]),
                wx, wy, storm_table[0], nfz_table[0], avoid_storms=False,
            )
            if not h_nfz2 and drain2 < drain:
                tx, ty, drain = tx2, ty2, drain2
        if bat + 1e-6 < drain:
            return {"type": "IDLE", "drone_id": drone["id"], "debug_label": "low_bat_hold"}
        return {"type": "MOVE", "drone_id": drone["id"], "x": round(tx, 3), "y": round(ty, 3), "debug_label": label}

    def decide(self, state: dict[str, Any]) -> list[dict[str, Any]]:
        tick = int(state["tick"])
        hubs = state["hubs"]
        hub_map = {h["id"]: h for h in hubs}
        blackouts = state["hub_blackouts"]
        orders = {o["id"]: o for o in state["orders"]}
        available = [o for o in state["orders"] if o["status"] == "AVAILABLE"]
        recon_zones = [
            rz for rz in state.get("recon_zones", [])
            if not rz["scanned"] and int(rz["active_tick"]) <= tick <= min(self.max_ticks - 24, int(rz["expire_tick"]))
        ]
        winds, storm_table, nfz_table, swept = _build_env_tables(state, horizon=56)

        hub_wait_counts: dict[str, int] = {h["id"]: 0 for h in hubs}
        hub_demand: dict[str, float] = {h["id"]: 0.0 for h in hubs}
        for o in available:
            ohid = o["hub_id"]
            hub_wait_counts[ohid] = hub_wait_counts.get(ohid, 0) + 1
            hub_demand[ohid] = hub_demand.get(ohid, 0.0) + float(o["base_reward"]) * PRIORITY_WEIGHT.get(o["priority"], 1.0)

        claimed: set[str] = set()
        pad_claims: dict[str, int] = {h["id"]: 0 for h in hubs}
        hub_drone_load: dict[str, int] = {h["id"]: 0 for h in hubs}
        actions: dict[str, dict[str, Any]] = {}

        alive = [d for d in state["drones"] if not d["crashed"]]
        docked_map: dict[str, dict[str, Any] | None] = {}
        for d in alive:
            dh = None
            for h in hubs:
                if distance(d["x"], d["y"], h["x"], h["y"]) <= HUB_DOCK_RADIUS:
                    dh = h
                    break
            docked_map[d["id"]] = dh
            if dh is not None:
                hub_drone_load[dh["id"]] += 1
            if d["id"] not in self.drone_sector:
                self.drone_sector[d["id"]] = dh["id"] if dh is not None else min(hubs, key=lambda h: (distance(d["x"], d["y"], h["x"], h["y"]), h["id"]))["id"]

        if tick % 10 == 0 and len(hubs) > 1:
            sec_dem: dict[str, float] = {h["id"]: 50.0 + hub_demand.get(h["id"], 0.0) for h in hubs}
            for h in hubs:
                if h["power_status"] == "OUTAGE":
                    sec_dem[h["id"]] *= 0.25
                elif h["power_status"] == "WARNING" and (h["blackout_in"] or 99) <= 12:
                    sec_dem[h["id"]] *= 0.55
            sec_cnt: dict[str, int] = {h["id"]: 0 for h in hubs}
            for d in alive:
                sh = self.drone_sector.get(d["id"], hubs[0]["id"])
                sec_cnt[sh] = sec_cnt.get(sh, 0) + 1
            moves = 0
            for d in sorted(alive, key=lambda x: x["id"]):
                if moves >= 2 or d["cargo"]:
                    continue
                cur_s = self.drone_sector.get(d["id"], hubs[0]["id"])
                if sec_cnt.get(cur_s, 0) <= 1 and sec_dem.get(cur_s, 0.0) > 120.0:
                    continue
                cur_r = sec_dem.get(cur_s, 1.0) / max(1, sec_cnt.get(cur_s, 1))
                best_h = max(hubs, key=lambda h: (sec_dem.get(h["id"], 1.0) / (sec_cnt.get(h["id"], 0) + 0.8), h["charge_pads"], h["id"]))
                if best_h["id"] != cur_s and (sec_dem.get(best_h["id"], 1.0) / (sec_cnt.get(best_h["id"], 0) + 0.8)) > cur_r * 1.65:
                    sec_cnt[cur_s] -= 1
                    sec_cnt[best_h["id"]] = sec_cnt.get(best_h["id"], 0) + 1
                    self.drone_sector[d["id"]] = best_h["id"]
                    moves += 1

        active_rz_ids = {rz["id"] for rz in recon_zones}
        for did in list(self.recon_assignment.keys()):
            if self.recon_assignment[did] not in active_rz_ids:
                self.recon_assignment.pop(did, None)

        # PHASE 1: Carrying cargo
        for drone in alive:
            if not drone["cargo"]:
                continue
            did = drone["id"]
            dclass = drone["drone_class"]
            dx, dy = float(drone["x"]), float(drone["y"])
            bat = float(drone["battery"])
            max_bat = float(drone["max_battery"])
            pw = float(drone["payload_weight"])
            docked_hub = docked_map[did]

            cargo_objs = [orders[oid] for oid in drone["cargo"] if oid in orders]
            if cargo_objs:
                saved = self.planned_order_seq.get(did, [])
                seq = [orders[oid] for oid in saved if oid in orders and oid in drone["cargo"]]
                if len(seq) != len(cargo_objs):
                    seq = _two_opt_sequence(dx, dy, cargo_objs, hubs)
                    self.planned_order_seq[did] = [o["id"] for o in seq]

                in_range = [o for o in seq if distance(dx, dy, o["x"], o["y"]) <= DELIVERY_RADIUS]
                if in_range and not in_nfz(dx, dy, nfz_table[0]):
                    drop_o = in_range[0]
                    w_after = max(0.0, pw - float(drop_o["weight"]))
                    deliv_drain = 0.0 if docked_hub else (0.3 * (STORM_BATTERY_MULT if in_storm(dx, dy, storm_table[0]) else 1.0))
                    rh, _, r_drain, _, _ = self._best_return_hub(dx, dy, dclass, w_after, 1, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True)
                    if rh is None:
                        rh, _, r_drain, _, _ = self._best_return_hub(dx, dy, dclass, w_after, 1, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=False)
                    if bat > deliv_drain + r_drain + 3.0:
                        actions[did] = {"type": "DELIVER", "drone_id": did, "order_id": drop_o["id"], "debug_label": f"del_{drop_o['priority'][:3]}"}
                        continue

                ok_full, val_full, _, _, _, _, _ = self._eval_batch_route(
                    dx, dy, seq, dclass, bat, 0, tick, hubs, hub_map, hub_wait_counts,
                    winds, storm_table, nfz_table, swept, blackouts, recon_zones, already_loaded=True,
                )
                # Dynamic in-flight re-sequencing for 2-order cargo if swapping improves SLA/freshness value
                if len(seq) == 2:
                    alt_seq = [seq[1], seq[0]]
                    ok_alt, val_alt, _, _, _, _, _ = self._eval_batch_route(
                        dx, dy, alt_seq, dclass, bat, 0, tick, hubs, hub_map, hub_wait_counts,
                        winds, storm_table, nfz_table, swept, blackouts, recon_zones, already_loaded=True,
                    )
                    if ok_alt and (not ok_full or val_alt > val_full * 1.03):
                        seq = alt_seq
                        ok_full = True
                        self.planned_order_seq[did] = [o["id"] for o in seq]
                chosen_next = seq[0] if ok_full else None
                if chosen_next is None:
                    best_single = None
                    for cand_o in seq:
                        ok_one, val_one, _, tk_one, _, _, _ = self._eval_batch_route(
                            dx, dy, [cand_o], dclass, bat, 0, tick, hubs, hub_map, hub_wait_counts,
                            winds, storm_table, nfz_table, swept, blackouts, recon_zones, already_loaded=True,
                        )
                        if ok_one:
                            sc = val_one / max(1, tk_one)
                            if best_single is None or sc > best_single[0]:
                                best_single = (sc, cand_o)
                    if best_single is not None:
                        chosen_next = best_single[1]

                if chosen_next is not None:
                    act = self._safe_move(drone, chosen_next["x"], chosen_next["y"], DELIV_AIM_R, winds, storm_table, nfz_table, f"go_{chosen_next['id']}")
                    if act["type"] == "MOVE":
                        nx, ny, s_drain, _, _ = _sim_one_move(dx, dy, act["x"], act["y"], dclass, pw, winds[0][0], winds[0][1], storm_table[0], nfz_table[0])
                        rh_n, _, r_dr_n, _, _ = self._best_return_hub(nx, ny, dclass, pw, 1, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=False)
                        if rh_n is not None and bat - s_drain >= r_dr_n + max(6.0, 0.06 * max_bat):
                            actions[did] = act
                            continue

            if docked_hub is not None:
                if docked_hub["power_status"] != "OUTAGE" and bat < max_bat - 0.5:
                    pad_claims[docked_hub["id"]] += 1
                    actions[did] = {"type": "CHARGE", "drone_id": did, "hub_id": docked_hub["id"], "debug_label": "chg_cargo"}
                else:
                    actions[did] = {"type": "IDLE", "drone_id": did, "debug_label": "hold_cargo"}
            else:
                rh, _, r_dr_p, _, pref_av = self._best_return_hub(dx, dy, dclass, pw, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True)
                if rh is None or r_dr_p > bat - 3.0:
                    rh, _, _, _, pref_av = self._best_return_hub(dx, dy, dclass, pw, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=False)
                if rh is not None:
                    actions[did] = self._safe_move(drone, rh["x"], rh["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rtb_{rh['id']}", avoid_storms=pref_av)
                else:
                    actions[did] = {"type": "IDLE", "drone_id": did, "debug_label": "rtb_hold"}

        # PHASE 2: Dedicated Recon Zone Sweep
        for rz in sorted(recon_zones, key=lambda r: (-int(r.get("hidden_order_count", 0)), r["id"])):
            if int(rz.get("hidden_order_count", 0)) <= 0:
                continue
            best_scout: tuple[float, dict[str, Any], float] | None = None
            for d in alive:
                did = d["id"]
                if did in actions or d["cargo"] or d["drone_class"] == "HEAVY":
                    continue
                sr = float(d["sensor_radius"]) - 4.0
                dx, dy = float(d["x"]), float(d["y"])
                bat = float(d["battery"])
                ok_r, t_r, d_r, ex, ey, nh_r = _eval_leg(
                    dx, dy, rz["x"], rz["y"], sr, d["drone_class"], 0.0,
                    0, tick, self.max_ticks, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=18,
                )
                if not ok_r or nh_r > 0 or t_r > 18:
                    continue
                rh, t_ret, d_ret, nh_ret, _ = self._best_return_hub(ex, ey, d["drone_class"], 0.0, t_r, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True)
                if rh is None or nh_ret > 0 or bat < d_r + d_ret + _safety_margin(d["drone_class"], d_r + d_ret):
                    continue
                assign_bonus = -8.0 if self.recon_assignment.get(did) == rz["id"] else 0.0
                cls_pen = 0.0 if d["drone_class"] == "SCOUT" else 6.0
                sc = t_r + 0.3 * t_ret + cls_pen + assign_bonus
                if best_scout is None or sc < best_scout[0]:
                    best_scout = (sc, d, sr)
            if best_scout is not None:
                _, sd, sr = best_scout
                self.recon_assignment[sd["id"]] = rz["id"]
                actions[sd["id"]] = self._safe_move(sd, rz["x"], rz["y"], sr, winds, storm_table, nfz_table, f"rz_{rz['id']}")

        # PHASE 3: Empty docked drones
        docked_empty = [d for d in alive if d["id"] not in actions and not d["cargo"] and docked_map[d["id"]] is not None]
        for d in docked_empty:
            self.planned_order_seq.pop(d["id"], None)
            dh = docked_map[d["id"]]
            assert dh is not None
            hid = dh["id"]
            if dh["power_status"] == "WARNING" and (dh["blackout_in"] or 99) <= 10 and float(d["battery"]) < 0.85 * float(d["max_battery"]) and pad_claims[hid] < int(dh["charge_pads"]):
                pad_claims[hid] += 1
                actions[d["id"]] = {"type": "CHARGE", "drone_id": d["id"], "hub_id": hid, "debug_label": "pre_bo_chg"}

        remaining_docked = [d for d in docked_empty if d["id"] not in actions]
        remaining_docked.sort(
            key=lambda d: (
                0 if (d["drone_class"] == "HEAVY" and any(o["hub_id"] == docked_map[d["id"]]["id"] and float(o["weight"]) > 7.5 for o in available)) else 1,
                float(d["max_payload"]),
                d["id"],
            )
        )

        for drone in remaining_docked:
            did = drone["id"]
            dclass = drone["drone_class"]
            dx, dy = float(drone["x"]), float(drone["y"])
            bat = float(drone["battery"])
            max_bat = float(drone["max_battery"])
            max_pl = float(drone["max_payload"])
            dh = docked_map[did]
            assert dh is not None
            hid = dh["id"]
            powered_now = dh["power_status"] != "OUTAGE"
            pads_free = powered_now and pad_claims[hid] < int(dh["charge_pads"])

            # Fast low-battery charge gate when pads are open
            if pads_free and bat < 0.50 * max_bat:
                pad_claims[hid] += 1
                actions[did] = {"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "chg_low"}
                continue

            local = [o for o in available if o["hub_id"] == hid and o["id"] not in claimed and float(o["weight"]) <= max_pl + 1e-6]
            batch, _, should_chg = (
                self._build_best_trip(
                    drone, local, tick, hubs, hub_map, hub_wait_counts,
                    winds, storm_table, nfz_table, swept, blackouts, recon_zones, pads_free=pads_free,
                )
                if local
                else ([], -1.0, False)
            )

            if batch and not should_chg:
                for o in batch:
                    claimed.add(o["id"])
                self.planned_order_seq[did] = [o["id"] for o in batch]
                lbl = f"ld_b{len(batch)}" if len(batch) > 1 else f"ld_{batch[0]['priority'][:4]}"
                actions[did] = {"type": "LOAD", "drone_id": did, "hub_id": hid, "order_ids": [o["id"] for o in batch], "debug_label": lbl}
                continue

            if powered_now and bat < 0.88 * max_bat and (pad_claims[hid] < int(dh["charge_pads"]) or bat < 0.55 * max_bat or bool(local)):
                pad_claims[hid] += 1
                actions[did] = {"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "charge"}
                continue

            best_repo: tuple[float, dict[str, Any], str] | None = None
            ms = float(drone["max_speed"])
            for th in hubs:
                if th["id"] == hid:
                    continue
                th_orders = [o for o in available if o["hub_id"] == th["id"] and o["id"] not in claimed and float(o["weight"]) <= max_pl + 1e-6]
                if not th_orders:
                    continue
                ok_r, t_r, d_r, _, _, nh_r = _eval_leg(dx, dy, th["x"], th["y"], HUB_AIM_R, dclass, 0.0, 0, tick, self.max_ticks, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=28)
                if not ok_r or nh_r > 0 or tick + t_r + 10 >= self.max_ticks:
                    continue
                powered_arr = _hub_powered_at(th["id"], tick + t_r, blackouts)
                if not powered_arr and bat < d_r + 0.65 * max_bat:
                    continue
                if bat < d_r + _safety_margin(dclass, d_r):
                    continue
                top_val = 0.0
                top_oid = th_orders[0]["id"]
                for o in th_orders[:8]:
                    t_o = max(1, math.ceil(max(1.0, distance(th["x"], th["y"], o["x"], o["y"]) - DELIV_AIM_R) / ms))
                    v = _order_score_value(o, tick + t_r + 1 + t_o, tick + t_r)
                    if v > top_val:
                        top_val = v
                        top_oid = o["id"]
                if top_val <= 0.0:
                    continue
                # Zone-inspired demand-per-drone balancing to prevent hub stampedes
                crowd_div = 1.0 + 0.55 * hub_drone_load.get(th["id"], 0)
                rscore = (top_val + 0.35 * hub_demand.get(th["id"], 0.0)) / ((t_r + 12.0) * crowd_div)
                if best_repo is None or rscore > best_repo[0]:
                    best_repo = (rscore, th, top_oid)

            if best_repo is not None:
                _, th, top_oid = best_repo
                claimed.add(top_oid)
                hub_drone_load[hid] = max(0, hub_drone_load[hid] - 1)
                hub_drone_load[th["id"]] = hub_drone_load.get(th["id"], 0) + 1
                actions[did] = self._safe_move(drone, th["x"], th["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"repo_{th['id']}")
                continue

            if powered_now and bat < max_bat - 0.5:
                pad_claims[hid] += 1
                actions[did] = {"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "top_up"}
            else:
                actions[did] = {"type": "IDLE", "drone_id": did, "debug_label": "dock_idle"}

        # PHASE 4: Empty airborne drones RTB safely
        for drone in alive:
            did = drone["id"]
            if did in actions:
                continue
            dclass = drone["drone_class"]
            dx, dy = float(drone["x"]), float(drone["y"])
            bat = float(drone["battery"])
            max_bat = float(drone["max_battery"])
            max_pl = float(drone["max_payload"])

            best_ret = None
            best_any = None
            for h in hubs:
                ok_r, t_r, d_r, _, _, nh_r = _eval_leg(dx, dy, h["x"], h["y"], HUB_AIM_R, dclass, 0.0, 0, tick, self.max_ticks + 50, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=38)
                av = True
                if not ok_r or nh_r > 0 or not _corridor_clear(dx, dy, h["x"], h["y"], swept):
                    ok_d, t_d, d_d, _, _, nh_d = _eval_leg(dx, dy, h["x"], h["y"], HUB_AIM_R, dclass, 0.0, 0, tick, self.max_ticks + 50, winds, storm_table, nfz_table, swept, avoid_storms=False, max_steps=38)
                    if ok_d and (not ok_r or (nh_d <= nh_r and d_d + 0.5 < d_r)):
                        ok_r, t_r, d_r, nh_r, av = ok_d, t_d, d_d, nh_d, False
                if not ok_r:
                    continue
                arr_t = tick + t_r
                powered_arr = _hub_powered_at(h["id"], arr_t, blackouts)
                any_key = (0 if nh_r == 0 else 1, d_r, 0 if powered_arr else 1, h["id"])
                if best_any is None or any_key < best_any[0]:
                    best_any = (any_key, h, av)
                if bat < d_r + _safety_margin(dclass, d_r) * 0.55:
                    continue
                work_bonus = 0.0
                pad_pen = 0.0
                if bat >= d_r + 0.42 * max_bat:
                    dem_per_d = hub_demand.get(h["id"], 0.0) / (hub_drone_load.get(h["id"], 0) + 1.0)
                    work_bonus = min(20.0, dem_per_d / 75.0)
                if bat < 0.65 * max_bat:
                    overflow = max(0, hub_drone_load.get(h["id"], 0) - int(h["charge_pads"]))
                    pad_pen = 4.0 * overflow
                sec_bonus = 5.0 if (self.drone_sector.get(did) == h["id"] and h["power_status"] == "ONLINE") else 0.0
                score = (0 if nh_r == 0 else 1, 0 if powered_arr else 1, d_r + pad_pen - work_bonus - sec_bonus, h["id"])
                if best_ret is None or score < best_ret[0]:
                    best_ret = (score, h, av)

            if best_ret is not None:
                _, th, pref_av = best_ret
                hub_drone_load[th["id"]] = hub_drone_load.get(th["id"], 0) + 1
                actions[did] = self._safe_move(drone, th["x"], th["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rtb_{th['id']}", avoid_storms=pref_av)
            elif best_any is not None:
                _, th, pref_av = best_any
                actions[did] = self._safe_move(drone, th["x"], th["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"emg_{th['id']}", avoid_storms=pref_av)
            else:
                nhub = min(hubs, key=lambda h: (distance(dx, dy, h["x"], h["y"]), h["id"]))
                actions[did] = self._safe_move(drone, nhub["x"], nhub["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"emg_{nhub['id']}", avoid_storms=True)

        return [actions[d["id"]] for d in state["drones"] if d["id"] in actions]
