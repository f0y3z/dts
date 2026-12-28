"""Hub-to-Hub Relay controller for Decode the Storm.

Strategy 7 (`relay`):
- Drafts HEAVY drones FIRST in fleet execution order (D01_H, D02_H, ...) followed by
  RUNNER and SCOUT drones so same-tick UNLOAD -> LOAD handoffs succeed in 0 ticks.
- Automatically detects relay-worthy orders whose drop point is much closer to another
  hub B than their origin hub A (with hub B roughly on the way).
- Heavies haul multi-order relay batches (up to 16 kg) from hub A to hub B and UNLOAD;
  faster Runners/Scouts at hub B pick them up on the exact same tick and finish delivery.
- Falls back smoothly to direct batched delivery whenever direct delivery beats relay.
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
    worst = 0.0
    for gx in (100.0, 300.0, 500.0, 700.0, 900.0):
        for gy in (100.0, 300.0, 500.0, 700.0, 900.0):
            d = min(distance(gx, gy, h["x"], h["y"]) for h in hubs)
            if d > worst:
                worst = d
    return worst


class SkyFleetController:
    """Hub-to-hub Heavy feeder + same-tick UNLOAD->LOAD relay controller."""

    def __init__(self, config: dict[str, Any]) -> None:
        self.config = config
        self.max_ticks = int(config.get("max_ticks", 240))
        self.planned_order_seq: dict[str, list[str]] = {}
        # relay_plan[drone_id] = target_hub_id when a Heavy is hauling a relay batch
        self.relay_plan: dict[str, str] = {}

    def select_fleet(self, config: dict[str, Any]) -> list[dict[str, str]] | None:
        """Draft HEAVYs FIRST (for 0-tick UNLOAD->LOAD handoff), then RUNNERs, then SCOUTs."""
        budget = int(config["fleet_budget"])
        max_size = int(config["max_fleet_size"])
        hubs = sorted(config["hubs"], key=lambda h: (-int(h["charge_pads"]), h["id"]))
        if not hubs:
            return None

        c_s, c_r, c_h = int(DRONE_SPECS["SCOUT"]["cost"]), int(DRONE_SPECS["RUNNER"]["cost"]), int(DRONE_SPECS["HEAVY"]["cost"])
        is_frontier = _map_frontier_score(hubs) > 495.0
        recons = config.get("initial_recon_zones", [])

        min_h = 2 if budget >= 750 else 1
        max_h = min(3 if (is_frontier or budget >= 1000) else 2, budget // c_h)
        min_r = 3 if (is_frontier and budget >= 850) else (2 if budget >= 680 else 1)
        max_s = 4

        best_combo = None
        for nh in range(min_h, max_h + 1):
            for nr in range(min_r, max_size - nh + 1):
                rem = budget - nh * c_h - nr * c_r
                if rem < 0:
                    break
                ns = min(max_s, max_size - nh - nr, rem // c_s)
                if ns < 1:
                    continue
                cost = nh * c_h + nr * c_r + ns * c_s
                w_h = 1.60 if is_frontier else 1.40
                w_r = 1.38 if is_frontier else 1.28
                w_s = 1.00
                score = nh * w_h + nr * w_r + ns * w_s + 0.003 * cost
                cand = (round(score, 6), nh + nr + ns, nh, nr)
                if best_combo is None or cand > best_combo:
                    best_combo = cand

        if best_combo is None:
            return [{"drone_class": "HEAVY", "home_hub": hubs[0]["id"]}]
        _, n_tot, nh, nr = best_combo
        ns = n_tot - nh - nr

        # IMPORTANT: HEAVY drones MUST be listed BEFORE RUNNER/SCOUT for same-tick UNLOAD->LOAD!
        classes = ["HEAVY"] * nh + ["RUNNER"] * nr + ["SCOUT"] * ns
        recon_hub_id = None
        if recons:
            rz0 = min(recons, key=lambda r: (int(r["active_tick"]), r["id"]))
            recon_hub_id = min(hubs, key=lambda h: (distance(h["x"], h["y"], rz0["x"], rz0["y"]), h["id"]))["id"]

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

    def _eval_direct_trip(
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
        rate = (tot_pts + 1150.0 * eff_ratio * len(seq)) / max(1.0, cycle_ticks)
        return True, rate, tot_drain, tot_ticks

    def _find_best_relay_batch(
        self, drone: dict[str, Any], cur_hub: dict[str, Any], local: list[dict[str, Any]],
        cur_tick: int, hubs: list[dict[str, Any]], winds: list[tuple[float, float]],
        storm_table: list[list[dict[str, Any]]], nfz_table: list[list[dict[str, Any]]],
        swept: list[dict[str, float]], blackouts: list[dict[str, Any]],
    ) -> tuple[float, str, list[dict[str, Any]]] | None:
        """Find best hub-to-hub Heavy relay batch from cur_hub to another hub B."""
        if drone["drone_class"] != "HEAVY" or len(hubs) < 2:
            return None
        hid = cur_hub["id"]
        dx, dy = float(drone["x"]), float(drone["y"])
        bat = float(drone["battery"])
        max_pl = float(drone["max_payload"])
        best: tuple[float, str, list[dict[str, Any]]] | None = None

        for target_h in hubs:
            thid = target_h["id"]
            if thid == hid:
                continue
            d_ab = distance(cur_hub["x"], cur_hub["y"], target_h["x"], target_h["y"])
            if d_ab < 180.0:
                continue

            # Collect orders at cur_hub that are significantly closer to target_h and deliverable by Runner/Scout (<=7.5kg)
            cands: list[tuple[float, dict[str, Any]]] = []
            for o in local:
                ow = float(o["weight"])
                if ow > 7.5:
                    continue
                d_ao = distance(cur_hub["x"], cur_hub["y"], o["x"], o["y"])
                d_bo = distance(target_h["x"], target_h["y"], o["x"], o["y"])
                # Target hub must sit strongly on the way and save substantial distance
                if d_bo < 0.78 * d_ao and (d_ab + d_bo) <= 1.32 * d_ao and d_ao >= 300.0:
                    # Estimate arrival at B + fast Runner/Scout hop from B to drop
                    t_ab_est = max(1, math.ceil(max(0.0, d_ab - HUB_AIM_R) / 22.0))
                    fast_spd = 42.0 if ow <= 4.0 else 32.0
                    t_bo_est = max(1, math.ceil(max(0.0, d_bo - DELIV_AIM_R) / fast_spd))
                    est_deliv = cur_tick + 1 + t_ab_est + 1 + t_bo_est + 2
                    if est_deliv > min(self.max_ticks - 1, int(o["deadline_tick"])):
                        continue
                    v = _order_score_value(o, est_deliv, cur_tick)
                    if o.get("perishable", False):
                        v *= 0.85  # slight penalty because perishable decays during Heavy haul
                    if v > 0.0:
                        cands.append((v / max(1.0, ow + 1.0), o))

            if len(cands) < 2:
                continue
            cands.sort(key=lambda x: (-x[0], x[1]["id"]))

            # Pack greedy knapsack up to max_payload (16 kg)
            batch: list[dict[str, Any]] = []
            tot_w = 0.0
            for _, o in cands:
                ow = float(o["weight"])
                if tot_w + ow <= max_pl + 1e-6:
                    batch.append(o)
                    tot_w += ow
                if len(batch) >= 5:
                    break
            if len(batch) < 2:
                continue

            # Validate exact Heavy flight cur_hub -> target_h carrying tot_w
            ok_ab, t_ab, d_ab_bat, _, _, nh_ab = _eval_leg(
                dx, dy, target_h["x"], target_h["y"], HUB_AIM_R, "HEAVY", tot_w,
                1, cur_tick, self.max_ticks, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=32,
            )
            if not ok_ab or nh_ab > 0:
                continue
            arr_b = cur_tick + 1 + t_ab
            if arr_b + 10 >= self.max_ticks:
                continue
            # Ensure Heavy can charge at B or safely reach a powered hub after unloading
            powered_b = _hub_powered_at(thid, arr_b, blackouts)
            if powered_b:
                req_bat = d_ab_bat + _safety_margin("HEAVY", d_ab_bat)
            else:
                rh, _, d_ret, nh_ret, _ = self._best_return_hub(
                    target_h["x"], target_h["y"], "HEAVY", 0.0, t_ab + 2, cur_tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True
                )
                if rh is None or nh_ret > 0:
                    continue
                req_bat = d_ab_bat + d_ret + _safety_margin("HEAVY", d_ab_bat + d_ret)
            if bat < req_bat:
                continue

            # Score relay batch: credit fraction of downstream delivery value attributable to trunk haul
            tot_val = 0.0
            for o in batch:
                fast_spd = 42.0 if float(o["weight"]) <= 4.0 else 32.0
                t_bo = max(1, math.ceil(max(0.0, distance(target_h["x"], target_h["y"], o["x"], o["y"]) - DELIV_AIM_R) / fast_spd))
                deliv_t = arr_b + 1 + t_bo
                if deliv_t <= min(self.max_ticks - 1, int(o["expire_tick"])):
                    tot_val += _order_score_value(o, deliv_t, cur_tick)
            if tot_val <= 0.0:
                continue
            cyc = 2.0 + t_ab + 0.48 * (d_ab_bat / CHARGE_RATE_PER_TICK)
            # Credit 75% of downstream value to the trunk feeder leg
            rate = (0.75 * tot_val) / max(1.0, cyc)
            if best is None or rate > best[0]:
                best = (rate, thid, batch)

        return best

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

        claimed: set[str] = set()
        pad_claims: dict[str, int] = {h["id"]: 0 for h in hubs}
        actions: dict[str, dict[str, Any]] = {}
        # Track orders UNLOADED by earlier-ID Heavies this tick so later-ID Scouts/Runners can LOAD on the exact same tick!
        same_tick_relayed: dict[str, list[dict[str, Any]]] = {h["id"]: [] for h in hubs}
        # Map drone_id -> fleet execution index so we only allow same-tick handoff from strictly earlier drones
        fleet_idx = {d["id"]: i for i, d in enumerate(state["drones"])}
        unloaded_by_idx: dict[str, int] = {}

        alive = [d for d in state["drones"] if not d["crashed"]]
        docked_map: dict[str, dict[str, Any] | None] = {}
        for d in alive:
            dh = None
            for h in hubs:
                if distance(d["x"], d["y"], h["x"], h["y"]) <= HUB_DOCK_RADIUS:
                    dh = h
                    break
            docked_map[d["id"]] = dh

        # PHASE 1: Process drones in strict fleet order for cargo (so Heavy UNLOAD runs before Runner/Scout LOAD!)
        for drone in alive:
            if not drone["cargo"]:
                self.relay_plan.pop(drone["id"], None)
                continue
            did = drone["id"]
            dclass = drone["drone_class"]
            dx, dy = float(drone["x"]), float(drone["y"])
            bat = float(drone["battery"])
            max_bat = float(drone["max_battery"])
            pw = float(drone["payload_weight"])
            docked_hub = docked_map[did]

            # 1a. Active Heavy Relay Mission
            relay_target_hid = self.relay_plan.get(did)
            if relay_target_hid is not None and relay_target_hid in hub_map:
                if docked_hub is not None and docked_hub["id"] == relay_target_hid:
                    # Arrived at target relay hub! UNLOAD all cargo for same-tick handoff!
                    unload_ids = [oid for oid in drone["cargo"] if oid in orders]
                    if unload_ids:
                        actions[did] = {
                            "type": "UNLOAD",
                            "drone_id": did,
                            "hub_id": relay_target_hid,
                            "order_ids": unload_ids,
                            "debug_label": f"rl_un{len(unload_ids)}",
                        }
                        self.relay_plan.pop(did, None)
                        for oid in unload_ids:
                            o_copy = dict(orders[oid])
                            o_copy["hub_id"] = relay_target_hid
                            o_copy["status"] = "AVAILABLE"
                            same_tick_relayed[relay_target_hid].append(o_copy)
                            unloaded_by_idx[oid] = fleet_idx[did]
                        continue
                else:
                    th = hub_map[relay_target_hid]
                    ok_leg, t_leg, d_leg, _, _, nh = _eval_leg(
                        dx, dy, th["x"], th["y"], HUB_AIM_R, dclass, pw,
                        0, tick, self.max_ticks, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=34,
                    )
                    arr_t = tick + t_leg
                    powered_arr = _hub_powered_at(relay_target_hid, arr_t, blackouts)
                    can_reach_safe = False
                    if ok_leg and nh == 0:
                        if powered_arr:
                            can_reach_safe = bat >= d_leg + _safety_margin(dclass, d_leg) * 0.70
                        else:
                            rh2, _, d_ret2, nh2, _ = self._best_return_hub(
                                th["x"], th["y"], dclass, 0.0, t_leg + 1, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True
                            )
                            can_reach_safe = rh2 is not None and nh2 == 0 and bat >= d_leg + d_ret2 + _safety_margin(dclass, d_leg + d_ret2) * 0.70
                    if can_reach_safe:
                        actions[did] = self._safe_move(drone, th["x"], th["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rl_to_{relay_target_hid}")
                        continue
                    self.relay_plan.pop(did, None)

            # 1b. Normal direct delivery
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

                ok_full, _, _, _ = self._eval_direct_trip(dx, dy, seq, dclass, bat, 0, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts, already_loaded=True)
                target_o = seq[0] if ok_full else None
                if target_o is None:
                    for cand_o in seq:
                        ok_1, _, _, _ = self._eval_direct_trip(dx, dy, [cand_o], dclass, bat, 0, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts, already_loaded=True)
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
                rh, _, r_dr_p, _, pref_av = self._best_return_hub(dx, dy, dclass, pw, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True)
                if rh is None or r_dr_p > bat - 3.0:
                    rh, _, _, _, pref_av = self._best_return_hub(dx, dy, dclass, pw, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=False)
                if rh is not None:
                    actions[did] = self._safe_move(drone, rh["x"], rh["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rtb_{rh['id']}", avoid_storms=pref_av)
                else:
                    actions[did] = {"type": "IDLE", "drone_id": did, "debug_label": "rtb_hold"}

        # PHASE 2: Recon sweep by fast Scout/Runner
        for rz in sorted(recon_zones, key=lambda r: (-int(r.get("hidden_order_count", 0)), r["id"])):
            if int(rz.get("hidden_order_count", 0)) <= 0:
                continue
            best_sc = None
            for d in alive:
                if d["id"] in actions or d["cargo"] or d["drone_class"] == "HEAVY":
                    continue
                sr = float(d["sensor_radius"]) - 4.0
                ok_r, t_r, d_r, ex, ey, nh_r = _eval_leg(d["x"], d["y"], rz["x"], rz["y"], sr, d["drone_class"], 0.0, 0, tick, self.max_ticks, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=18)
                if not ok_r or nh_r > 0 or t_r > 16:
                    continue
                rh, t_ret, d_ret, nh_ret, _ = self._best_return_hub(ex, ey, d["drone_class"], 0.0, t_r, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True)
                if rh is None or nh_ret > 0 or float(d["battery"]) < d_r + d_ret + _safety_margin(d["drone_class"], d_r + d_ret):
                    continue
                sc = t_r + (0.0 if d["drone_class"] == "SCOUT" else 5.0)
                if best_sc is None or sc < best_sc[0]:
                    best_sc = (sc, d, sr)
            if best_sc is not None:
                _, sd, sr = best_sc
                actions[sd["id"]] = self._safe_move(sd, rz["x"], rz["y"], sr, winds, storm_table, nfz_table, f"rz_{rz['id']}")

        # PHASE 3: Empty docked drones (in fleet order so same-tick handoff index invariant always holds)
        for drone in alive:
            did = drone["id"]
            if did in actions or docked_map[did] is None:
                continue
            self.planned_order_seq.pop(did, None)
            dclass = drone["drone_class"]
            dx, dy = float(drone["x"]), float(drone["y"])
            bat = float(drone["battery"])
            max_bat = float(drone["max_battery"])
            max_pl = float(drone["max_payload"])
            ms = float(drone["max_speed"])
            dh = docked_map[did]
            assert dh is not None
            hid = dh["id"]
            powered_now = dh["power_status"] != "OUTAGE"
            my_idx = fleet_idx[did]

            if dh["power_status"] == "WARNING" and (dh["blackout_in"] or 99) <= 10 and bat < 0.85 * max_bat and pad_claims[hid] < int(dh["charge_pads"]):
                pad_claims[hid] += 1
                actions[did] = {"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "pre_bo_chg"}
                continue

            # Local orders include both AVAILABLE orders at hid AND same-tick relayed orders unloaded by strictly earlier drones!
            local = [o for o in available if o["hub_id"] == hid and o["id"] not in claimed and float(o["weight"]) <= max_pl + 1e-6]
            for ro in same_tick_relayed.get(hid, []):
                if ro["id"] not in claimed and float(ro["weight"]) <= max_pl + 1e-6 and unloaded_by_idx.get(ro["id"], 999) < my_idx:
                    local.append(ro)

            local.sort(key=lambda o: (-_order_score_value(o, tick + 1 + max(1, math.ceil(distance(dx, dy, o["x"], o["y"]) / ms)), tick) / (2.0 * max(1, math.ceil(distance(dx, dy, o["x"], o["y"]) / ms)) + 6.0), o["id"]))

            # Best direct trip (single or 2-order batch)
            best_direct: tuple[float, list[dict[str, Any]]] | None = None
            for o1 in local[:8]:
                ok1, r1, _, _ = self._eval_direct_trip(dx, dy, [o1], dclass, bat, 1, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts)
                if not ok1:
                    continue
                if best_direct is None or r1 > best_direct[0]:
                    best_direct = (r1, [o1])
                partners = [o2 for o2 in local[:16] if o2["id"] != o1["id"] and float(o1["weight"]) + float(o2["weight"]) <= max_pl + 1e-6]
                partners.sort(key=lambda o2: (distance(o1["x"], o1["y"], o2["x"], o2["y"]), o2["id"]))
                for o2 in partners[:3]:
                    ok2, r2, _, _ = self._eval_direct_trip(dx, dy, [o1, o2], dclass, bat, 1, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts)
                    if ok2 and r2 * 1.05 > best_direct[0]:
                        best_direct = (r2 * 1.05, [o1, o2])

            # Compare with Heavy relay batch!
            relay_opt = self._find_best_relay_batch(drone, dh, local, tick, hubs, winds, storm_table, nfz_table, swept, blackouts)
            if relay_opt is not None and (best_direct is None or relay_opt[0] > best_direct[0]):
                _, target_hid, rbatch = relay_opt
                for o in rbatch:
                    claimed.add(o["id"])
                self.relay_plan[did] = target_hid
                actions[did] = {
                    "type": "LOAD",
                    "drone_id": did,
                    "hub_id": hid,
                    "order_ids": [o["id"] for o in rbatch],
                    "debug_label": f"rl_ld{len(rbatch)}_{target_hid}",
                }
                continue

            if best_direct is not None:
                seq = best_direct[1]
                for o in seq:
                    claimed.add(o["id"])
                self.planned_order_seq[did] = [o["id"] for o in seq]
                actions[did] = {
                    "type": "LOAD",
                    "drone_id": did,
                    "hub_id": hid,
                    "order_ids": [o["id"] for o in seq],
                    "debug_label": f"ld_b{len(seq)}" if len(seq) > 1 else "ld_1",
                }
                continue

            if powered_now and bat < 0.85 * max_bat and (pad_claims[hid] < int(dh["charge_pads"]) or bat < 0.55 * max_bat):
                pad_claims[hid] += 1
                actions[did] = {"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "charge"}
                continue

            # Reposition to hub with unclaimed work (preferring hub where a Heavy is about to unload!)
            incoming_relay_hubs = set(self.relay_plan.values())
            best_repo = None
            for th in hubs:
                if th["id"] == hid:
                    continue
                th_o = [o for o in available if o["hub_id"] == th["id"] and o["id"] not in claimed and float(o["weight"]) <= max_pl + 1e-6]
                bonus_relay = 250000.0 if (dclass != "HEAVY" and th["id"] in incoming_relay_hubs) else 0.0
                if not th_o and bonus_relay <= 0.0:
                    continue
                ok_r, t_r, d_r, _, _, nh_r = _eval_leg(dx, dy, th["x"], th["y"], HUB_AIM_R, dclass, 0.0, 0, tick, self.max_ticks, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=28)
                if not ok_r or nh_r > 0 or tick + t_r + 10 >= self.max_ticks:
                    continue
                if not _hub_powered_at(th["id"], tick + t_r, blackouts) and bat < d_r + 0.65 * max_bat:
                    continue
                if bat < d_r + _safety_margin(dclass, d_r):
                    continue
                top_v = max((_order_score_value(o, tick + t_r + 1 + max(1, math.ceil(distance(th["x"], th["y"], o["x"], o["y"]) / ms)), tick + t_r) for o in th_o[:8]), default=0.0)
                sc = (top_v + bonus_relay) / (t_r + 12.0)
                if sc > 0.0 and (best_repo is None or sc > best_repo[0]):
                    best_repo = (sc, th, th_o[0]["id"] if th_o else "")

            if best_repo is not None:
                _, th, oid = best_repo
                if oid:
                    claimed.add(oid)
                actions[did] = self._safe_move(drone, th["x"], th["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"repo_{th['id']}")
            elif powered_now and bat < max_bat - 0.5:
                pad_claims[hid] += 1
                actions[did] = {"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "top_up"}
            else:
                actions[did] = {"type": "IDLE", "drone_id": did, "debug_label": "dock_idle"}

        # PHASE 4: Airborne empty drones RTB safely
        for drone in alive:
            did = drone["id"]
            if did in actions:
                continue
            dclass = drone["drone_class"]
            dx, dy = float(drone["x"]), float(drone["y"])
            bat = float(drone["battery"])
            rh, _, r_dr_p, _, pref_av = self._best_return_hub(dx, dy, dclass, 0.0, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True)
            if rh is None or r_dr_p > bat - 3.0:
                rh, _, _, _, pref_av = self._best_return_hub(dx, dy, dclass, 0.0, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=False)
            if rh is not None:
                actions[did] = self._safe_move(drone, rh["x"], rh["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rtb_{rh['id']}", avoid_storms=pref_av)
            else:
                nhub = min(hubs, key=lambda h: (distance(dx, dy, h["x"], h["y"]), h["id"]))
                actions[did] = self._safe_move(drone, nhub["x"], nhub["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"emg_{nhub['id']}", avoid_storms=True)

        return [actions[d["id"]] for d in state["drones"] if d["id"] in actions]
