"""Global Marginal-Value Auction controller for Decode the Storm.

Strategy 5 (`auction`):
- Every idle/docked drone evaluates candidate single and batched trips (plus recon
  sweeps and hub-reposition bids) and submits marginal-value bids.
- A global auction clears assignments iteratively using regret / marginal surplus
  (best bid minus second-best disjoint bid), ensuring scarce classes (Heavies for
  >7.5 kg cargo, Scouts for fast perishables/recon) win their highest-leverage tasks.
- Strict exact-physics battery safety, blackout awareness, and storm/NFZ avoidance.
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
        cur_storms.append({"x": float(s["x"]), "y": float(s["y"]), "vx": float(s["vx"]), "vy": float(s["vy"]), "r0": rad, "rf": rf})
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
        storm_table.append([{"x": s["x"], "y": s["y"], "radius": (s["r0"] if k == 0 else s["rf"]) + pad} for s in cur_storms])

    raw_nfzs = state["no_fly_zones"]
    nfz_table: list[list[dict[str, Any]]] = []
    for k in range(horizon + 1):
        t = cur_tick + k
        pad = 2.0 if k == 0 else 3.2
        nfz_table.append([
            {"x": float(z["x"]), "y": float(z["y"]), "radius": float(z["radius"]) + pad, "status": "ACTIVE"}
            for z in raw_nfzs if z["start_tick"] <= t <= z["end_tick"]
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
    drain = (spec["base_drain"] + DIST_DRAIN_COEFF * actual_d + WEIGHT_DRAIN_COEFF * payload_w) * (STORM_BATTERY_MULT if hit_storm else 1.0)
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


def _corridor_clear(sx: float, sy: float, gx: float, gy: float, swept: list[dict[str, float]]) -> bool:
    for c in swept:
        if segment_intersects_circle(sx, sy, gx, gy, c["x"], c["y"], c["r"]):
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
    if _corridor_clear(sx, sy, px, py, swept):
        spec = DRONE_SPECS[dclass]
        ms = spec["max_speed"]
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


def _map_frontier_score(hubs: list[dict[str, Any]]) -> float:
    """Measure max distance from a 5x5 grid across [100..900]^2 to nearest hub."""
    worst = 0.0
    for gx in (100.0, 300.0, 500.0, 700.0, 900.0):
        for gy in (100.0, 300.0, 500.0, 700.0, 900.0):
            d = min(distance(gx, gy, h["x"], h["y"]) for h in hubs)
            if d > worst:
                worst = d
    return worst


class SkyFleetController:
    """Global marginal-value auction controller with regret-based winner clearing."""

    def __init__(self, config: dict[str, Any]) -> None:
        self.config = config
        self.max_ticks = int(config.get("max_ticks", 240))
        self.planned_order_seq: dict[str, list[str]] = {}

    def select_fleet(self, config: dict[str, Any]) -> list[dict[str, str]] | None:
        """Stateless knapsack fleet adapting to frontier coverage, pads, and recon."""
        budget = int(config["fleet_budget"])
        max_size = int(config["max_fleet_size"])
        hubs = sorted(config["hubs"], key=lambda h: (-int(h["charge_pads"]), h["id"]))
        if not hubs:
            return None

        c_s, c_r, c_h = int(DRONE_SPECS["SCOUT"]["cost"]), int(DRONE_SPECS["RUNNER"]["cost"]), int(DRONE_SPECS["HEAVY"]["cost"])
        total_pads = sum(int(h["charge_pads"]) for h in hubs)
        recons = config.get("initial_recon_zones", [])
        frontier_dist = _map_frontier_score(hubs)
        is_frontier = frontier_dist > 495.0
        pad_tight = total_pads <= max(4, len(hubs) + 1)

        min_h = 2 if budget >= 750 else (1 if budget >= 450 else 0)
        max_h = min(3 if (is_frontier or budget >= 1020) else 2, budget // c_h)
        min_r = 3 if (is_frontier and budget >= 850) else (2 if budget >= 680 else 1)
        max_s = 3 if is_frontier else 4

        best_combo: tuple[float, int, int, int] | None = None
        for nh in range(min_h, max_h + 1):
            for nr in range(min_r, max_size - nh + 1):
                rem = budget - nh * c_h - nr * c_r
                if rem < 0:
                    break
                ns = min(max_s, max_size - nh - nr, rem // c_s)
                if ns < 1:
                    continue
                n_tot = nh + nr + ns
                cost = nh * c_h + nr * c_r + ns * c_s
                w_s = 0.92 if (is_frontier or pad_tight) else 1.08
                w_r = 1.40 if (is_frontier or pad_tight) else 1.30
                w_h = 1.56 if (is_frontier or pad_tight) else 1.38
                score = nh * w_h + nr * w_r + ns * w_s + 0.003 * cost
                if recons and ns >= 2:
                    score += 0.15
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

        classes = ["HEAVY"] * nh + ["RUNNER"] * nr + ["SCOUT"] * ns
        draft: list[dict[str, str]] = []
        hub_counts: dict[str, int] = {h["id"]: 0 for h in hubs}
        for dclass in classes:
            if dclass == "SCOUT" and recon_hub_id is not None and not any(
                x["drone_class"] == "SCOUT" and x["home_hub"] == recon_hub_id for x in draft
            ):
                chosen_h = recon_hub_id
            else:
                chosen_h = min(hubs, key=lambda h: (hub_counts[h["id"]] / max(1, int(h["charge_pads"])), hub_counts[h["id"]], h["id"]))["id"]
            hub_counts[chosen_h] += 1
            draft.append({"drone_class": dclass, "home_hub": chosen_h})
        return draft

    def _best_return_hub(
        self, sx: float, sy: float, dclass: str, payload_w: float, start_offset: int, cur_tick: int,
        hubs: list[dict[str, Any]], winds: list[tuple[float, float]],
        storm_table: list[list[dict[str, Any]]], nfz_table: list[list[dict[str, Any]]],
        swept: list[dict[str, float]], blackouts: list[dict[str, Any]], require_power: bool = True,
    ) -> tuple[dict[str, Any] | None, int, float, int, bool]:
        """Returns (hub, ticks, drain, nfz_hits, prefer_avoid_storms)."""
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

    def _eval_trip(
        self, sx: float, sy: float, seq: list[dict[str, Any]], dclass: str, bat: float,
        start_offset: int, cur_tick: int, hubs: list[dict[str, Any]], hub_map: dict[str, dict[str, Any]],
        winds: list[tuple[float, float]], storm_table: list[list[dict[str, Any]]],
        nfz_table: list[list[dict[str, Any]]], swept: list[dict[str, float]],
        blackouts: list[dict[str, Any]], already_loaded: bool = False,
    ) -> tuple[bool, float, float, int]:
        cx, cy = sx, sy
        rem_w = sum(float(o["weight"]) for o in seq)
        t_off = start_offset
        tot_drain = 0.0
        tot_pts = 0.0
        tot_work = 0.0
        any_storm = False

        for o in seq:
            if not _corridor_clear(cx, cy, o["x"], o["y"], swept):
                any_storm = True
            ok, t_leg, d_leg, nx, ny, nh = _eval_leg(
                cx, cy, o["x"], o["y"], DELIV_AIM_R, dclass, rem_w,
                t_off, cur_tick, self.max_ticks, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=34,
            )
            if not ok or nh > 0:
                return False, 0.0, 9999.0, 999
            deliv_t = cur_tick + t_off + t_leg
            if deliv_t > min(self.max_ticks - 1, int(o["expire_tick"])):
                return False, 0.0, 9999.0, 999
            flt = int(o["first_loaded_tick"]) if (already_loaded and o.get("first_loaded_tick") is not None) else cur_tick
            pts = _order_score_value(o, deliv_t, flt)
            if pts <= 0.0:
                return False, 0.0, 9999.0, 999
            slack = int(o["deadline_tick"]) - deliv_t
            if 0 <= slack <= 9 and o["priority"] in ("CRITICAL", "URGENT"):
                pts *= 1.15
            tot_pts += pts
            oh = hub_map[o["origin_hub_id"]]
            tot_work += (float(o["weight"]) + WORK_WEIGHT_FLOOR) * distance(oh["x"], oh["y"], o["x"], o["y"])
            tot_drain += d_leg + 0.8
            rem_w = max(0.0, rem_w - float(o["weight"]))
            t_off += t_leg + 1
            cx, cy = nx, ny

        rh, t_ret, d_ret, nh_ret, _ = self._best_return_hub(
            cx, cy, dclass, 0.0, t_off, cur_tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True
        )
        if rh is None or nh_ret > 0:
            return False, 0.0, 9999.0, 999

        tot_drain += d_ret
        tot_ticks = (t_off - start_offset) + t_ret + (0 if already_loaded else 1)
        margin_mult = 0.85 if already_loaded else 1.0
        if bat < tot_drain + _safety_margin(dclass, tot_drain, near_storm=any_storm) * margin_mult:
            return False, 0.0, tot_drain, tot_ticks

        eff_ratio = tot_work / max(1.0, tot_drain)
        cycle_ticks = tot_ticks + 0.48 * (tot_drain / CHARGE_RATE_PER_TICK)
        bid = (tot_pts + 1150.0 * eff_ratio * len(seq)) / max(1.0, cycle_ticks)
        return True, bid, tot_drain, tot_ticks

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

        pad_claims: dict[str, int] = {h["id"]: 0 for h in hubs}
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

        # PHASE 1: Drones carrying cargo (deliver or RTB safely)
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
                    seq = sorted(cargo_objs, key=lambda o: (distance(dx, dy, o["x"], o["y"]), o["id"]))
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
                        actions[did] = {"type": "DELIVER", "drone_id": did, "order_id": drop_o["id"], "debug_label": "deliver"}
                        continue

                ok_full, _, _, _ = self._eval_trip(dx, dy, seq, dclass, bat, 0, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts, already_loaded=True)
                target_o = seq[0] if ok_full else None
                if target_o is None:
                    for cand_o in seq:
                        ok_1, _, _, _ = self._eval_trip(dx, dy, [cand_o], dclass, bat, 0, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts, already_loaded=True)
                        if ok_1:
                            target_o = cand_o
                            break

                if target_o is not None:
                    act = self._safe_move(drone, target_o["x"], target_o["y"], DELIV_AIM_R, winds, storm_table, nfz_table, f"go_{target_o['id']}")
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
                rh, _, _, _, pref_av = self._best_return_hub(dx, dy, dclass, pw, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True)
                if rh is None:
                    rh, _, _, _, pref_av = self._best_return_hub(dx, dy, dclass, pw, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=False)
                if rh is not None:
                    actions[did] = self._safe_move(drone, rh["x"], rh["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rtb_{rh['id']}", avoid_storms=pref_av)
                else:
                    actions[did] = {"type": "IDLE", "drone_id": did, "debug_label": "rtb_hold"}

        # PHASE 2: Build global bid list for all empty docked drones (orders, 2-order pairs, and recon sweeps!)
        bidders = [d for d in alive if d["id"] not in actions and not d["cargo"] and docked_map[d["id"]] is not None]
        for d in bidders:
            self.planned_order_seq.pop(d["id"], None)
            dh = docked_map[d["id"]]
            assert dh is not None
            if (
                dh["power_status"] == "WARNING"
                and dh["blackout_in"] is not None
                and dh["blackout_in"] <= 10
                and float(d["battery"]) < 0.85 * float(d["max_battery"])
                and pad_claims[dh["id"]] < int(dh["charge_pads"])
            ):
                pad_claims[dh["id"]] += 1
                actions[d["id"]] = {"type": "CHARGE", "drone_id": d["id"], "hub_id": dh["id"], "debug_label": "pre_bo_chg"}

        active_bidders = [d for d in bidders if d["id"] not in actions]
        # bids_by_drone[did] = list of (bid_value, task_type, item_ids_tuple, payload_info)
        bids_by_drone: dict[str, list[tuple[float, str, tuple[str, ...], Any]]] = {d["id"]: [] for d in active_bidders}

        for drone in active_bidders:
            did = drone["id"]
            dclass = drone["drone_class"]
            dx, dy = float(drone["x"]), float(drone["y"])
            bat = float(drone["battery"])
            max_pl = float(drone["max_payload"])
            ms = float(drone["max_speed"])
            dh = docked_map[did]
            assert dh is not None
            hid = dh["id"]

            # 2a. Local single-order & paired-batch bids
            local = [o for o in available if o["hub_id"] == hid and float(o["weight"]) <= max_pl + 1e-6]
            local.sort(
                key=lambda o: (
                    -(_order_score_value(o, tick + 1 + max(1, math.ceil(max(1.0, distance(dx, dy, o["x"], o["y"]) - DELIV_AIM_R) / ms)), tick)
                      / (2.0 * max(1, math.ceil(max(1.0, distance(dx, dy, o["x"], o["y"]) - DELIV_AIM_R) / ms)) + 6.0)),
                    o["id"],
                )
            )
            valid_singles: list[tuple[float, dict[str, Any]]] = []
            for o in local[:10]:
                ok, bid, _, _ = self._eval_trip(dx, dy, [o], dclass, bat, 1, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts)
                if ok:
                    bids_by_drone[did].append((bid, "LOAD", (o["id"],), (hid, [o["id"]])))
                    valid_singles.append((bid, o))

            # Pair best singles with a nearby partner for 2-order batch bids
            for _, o1 in valid_singles[:4]:
                partners = [
                    o2 for o2 in local[:16]
                    if o2["id"] != o1["id"] and float(o1["weight"]) + float(o2["weight"]) <= max_pl + 1e-6
                ]
                partners.sort(key=lambda o2: (distance(o1["x"], o1["y"], o2["x"], o2["y"]), o2["id"]))
                for o2 in partners[:3]:
                    seq = [o1, o2]
                    ok2, bid2, _, _ = self._eval_trip(dx, dy, seq, dclass, bat, 1, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts)
                    if ok2:
                        # Small batch synergy bonus to reward higher energy efficiency
                        bids_by_drone[did].append((bid2 * 1.06, "LOAD", (o1["id"], o2["id"]), (hid, [o1["id"], o2["id"]])))

            # 2b. Recon sweep bids (virtual task id = "RZ:<id>")
            if dclass != "HEAVY":
                sr = float(drone["sensor_radius"]) - 4.0
                for rz in recon_zones:
                    if int(rz.get("hidden_order_count", 0)) <= 0:
                        continue
                    ok_r, t_r, d_r, ex, ey, nh_r = _eval_leg(
                        dx, dy, rz["x"], rz["y"], sr, dclass, 0.0,
                        0, tick, self.max_ticks, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=18,
                    )
                    if not ok_r or nh_r > 0 or t_r > 16:
                        continue
                    rh, t_ret, d_ret, nh_ret, _ = self._best_return_hub(ex, ey, dclass, 0.0, t_r, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True)
                    if rh is None or nh_ret > 0:
                        continue
                    if bat < d_r + d_ret + _safety_margin(dclass, d_r + d_ret):
                        continue
                    rz_bid = (140000.0 * int(rz["hidden_order_count"])) / max(2.0, t_r + 0.5 * t_ret)
                    bids_by_drone[did].append((rz_bid, "RECON", (f"RZ:{rz['id']}",), (rz, sr)))

            # Sort bids descending deterministically
            bids_by_drone[did].sort(key=lambda b: (-b[0], b[2]))

        # PHASE 3: Global Iterative Regret / Marginal-Surplus Auction Clearing
        claimed_items: set[str] = set()
        unassigned = [d["id"] for d in active_bidders]
        drone_by_id = {d["id"]: d for d in alive}

        while unassigned:
            best_winner: tuple[float, float, str, tuple[float, str, tuple[str, ...], Any]] | None = None
            still_has_bid: list[str] = []
            for did in unassigned:
                # Filter out bids conflicting with already-claimed orders/recons
                valid = [b for b in bids_by_drone[did] if not any(item in claimed_items for item in b[2])]
                bids_by_drone[did] = valid
                if not valid:
                    continue
                still_has_bid.append(did)
                top = valid[0]
                # Second-best disjoint bid (different item set)
                second_val = 0.0
                for b in valid[1:]:
                    if not any(item in top[2] for item in b[2]):
                        second_val = b[0]
                        break
                regret = top[0] - second_val
                # Priority key: blend absolute value and marginal regret (Vickrey-like global surplus)
                priority = 0.55 * top[0] + 0.45 * regret
                if best_winner is None or (priority, top[0], did) > (best_winner[0], best_winner[1], best_winner[2]):
                    best_winner = (priority, top[0], did, top)

            if best_winner is None:
                break
            _, _, win_did, win_bid = best_winner
            unassigned = [d for d in still_has_bid if d != win_did]
            for item in win_bid[2]:
                claimed_items.add(item)

            _, ttype, _, info = win_bid
            if ttype == "LOAD":
                hid, oids = info
                self.planned_order_seq[win_did] = list(oids)
                actions[win_did] = {
                    "type": "LOAD",
                    "drone_id": win_did,
                    "hub_id": hid,
                    "order_ids": oids,
                    "debug_label": f"auc_b{len(oids)}" if len(oids) > 1 else "auc_ld",
                }
            elif ttype == "RECON":
                rz, sr = info
                actions[win_did] = self._safe_move(
                    drone_by_id[win_did], rz["x"], rz["y"], sr, winds, storm_table, nfz_table, f"rz_{rz['id']}"
                )

        # PHASE 4: Remaining docked drones charge or reposition; airborne empty drones RTB
        for drone in active_bidders:
            did = drone["id"]
            if did in actions:
                continue
            dclass = drone["drone_class"]
            dx, dy = float(drone["x"]), float(drone["y"])
            bat = float(drone["battery"])
            max_bat = float(drone["max_battery"])
            max_pl = float(drone["max_payload"])
            dh = docked_map[did]
            assert dh is not None
            hid = dh["id"]
            powered_now = dh["power_status"] != "OUTAGE"

            if powered_now and bat < 0.85 * max_bat and (pad_claims[hid] < int(dh["charge_pads"]) or bat < 0.55 * max_bat):
                pad_claims[hid] += 1
                actions[did] = {"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "charge"}
                continue

            # Reposition to hub with highest unclaimed order value
            best_repo = None
            ms = float(drone["max_speed"])
            for th in hubs:
                if th["id"] == hid:
                    continue
                th_o = [o for o in available if o["hub_id"] == th["id"] and o["id"] not in claimed_items and float(o["weight"]) <= max_pl + 1e-6]
                if not th_o:
                    continue
                ok_r, t_r, d_r, _, _, nh_r = _eval_leg(dx, dy, th["x"], th["y"], HUB_AIM_R, dclass, 0.0, 0, tick, self.max_ticks, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=28)
                if not ok_r or nh_r > 0 or tick + t_r + 10 >= self.max_ticks:
                    continue
                if not _hub_powered_at(th["id"], tick + t_r, blackouts) and bat < d_r + 0.65 * max_bat:
                    continue
                if bat < d_r + _safety_margin(dclass, d_r):
                    continue
                top_v = max(_order_score_value(o, tick + t_r + 1 + max(1, math.ceil(distance(th["x"], th["y"], o["x"], o["y"]) / ms)), tick + t_r) for o in th_o[:8])
                if top_v <= 0.0:
                    continue
                sc = top_v / (t_r + 12.0)
                if best_repo is None or sc > best_repo[0]:
                    best_repo = (sc, th, th_o[0]["id"])

            if best_repo is not None:
                _, th, oid = best_repo
                claimed_items.add(oid)
                actions[did] = self._safe_move(drone, th["x"], th["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"repo_{th['id']}")
            elif powered_now and bat < max_bat - 0.5:
                pad_claims[hid] += 1
                actions[did] = {"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "top_up"}
            else:
                actions[did] = {"type": "IDLE", "drone_id": did, "debug_label": "dock_idle"}

        for drone in alive:
            did = drone["id"]
            if did in actions:
                continue
            dclass = drone["drone_class"]
            dx, dy = float(drone["x"]), float(drone["y"])
            bat = float(drone["battery"])
            max_bat = float(drone["max_battery"])
            max_pl = float(drone["max_payload"])

            rh, _, _, _, pref_av = self._best_return_hub(dx, dy, dclass, 0.0, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True)
            if rh is None:
                rh, _, _, _, pref_av = self._best_return_hub(dx, dy, dclass, 0.0, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=False)
            if rh is not None:
                actions[did] = self._safe_move(drone, rh["x"], rh["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rtb_{rh['id']}", avoid_storms=pref_av)
            else:
                nhub = min(hubs, key=lambda h: (distance(dx, dy, h["x"], h["y"]), h["id"]))
                actions[did] = self._safe_move(drone, nhub["x"], nhub["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"emg_{nhub['id']}", avoid_storms=False)

        return [actions[d["id"]] for d in state["drones"] if d["id"] in actions]
