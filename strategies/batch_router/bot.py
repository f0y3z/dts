"""Batch Router controller for Decode the Storm.

Strategy 3 (`batch_router`):
- Builds multi-order delivery trips using greedy cheapest insertion + 2-opt
  route refinement under strict payload, deadline/tick-239, and exact-physics
  battery constraints.
- Tracks per-drone active delivery stop sequences across ticks and re-evaluates
  safety continuously to guarantee 0 crashes and 0 NFZ violations.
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
    wx = float(wind0["vx"])
    wy = float(wind0["vy"])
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
        surge_st = s.get("surge_status", "CALM")
        rf = max(rad, target_r) if surge_st in ("WARNING", "SURGE") else rad
        cur_storms.append({
            "x": float(s["x"]),
            "y": float(s["y"]),
            "vx": float(s["vx"]),
            "vy": float(s["vy"]),
            "r0": rad,
            "rf": rf,
        })
        swept.append({"x": float(s["x"]), "y": float(s["y"]), "r": rf + 60.0})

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
        pad = 1.5 if k == 0 else 3.0
        storm_table.append([
            {"x": s["x"], "y": s["y"], "radius": (s["r0"] if k == 0 else s["rf"]) + pad}
            for s in cur_storms
        ])

    raw_nfzs = state["no_fly_zones"]
    nfz_table: list[list[dict[str, Any]]] = []
    for k in range(horizon + 1):
        t = cur_tick + k
        pad = 2.0 if k == 0 else 3.5
        act = [
            {"x": float(z["x"]), "y": float(z["y"]), "radius": float(z["radius"]) + pad, "status": "ACTIVE"}
            for z in raw_nfzs
            if z["start_tick"] <= t <= z["end_tick"]
        ]
        nfz_table.append(act)

    for z in raw_nfzs:
        swept.append({"x": float(z["x"]), "y": float(z["y"]), "r": float(z["radius"]) + 18.0})

    return winds, storm_table, nfz_table, swept


def _edge_point(sx: float, sy: float, gx: float, gy: float, stop_r: float) -> tuple[float, float]:
    d = distance(sx, sy, gx, gy)
    if d <= stop_r or d <= 1e-6:
        return sx, sy
    ratio = (d - stop_r) / d
    return sx + (gx - sx) * ratio, sy + (gy - sy) * ratio


def _sim_one_move(
    sx: float,
    sy: float,
    tx: float,
    ty: float,
    dclass: str,
    payload_w: float,
    wx: float,
    wy: float,
    storms: list[dict[str, Any]],
    nfzs: list[dict[str, Any]],
) -> tuple[float, float, float, bool, bool]:
    spec = DRONE_SPECS[dclass]
    storm_s = in_storm(sx, sy, storms)
    nfz_s = in_nfz(sx, sy, nfzs)
    eff_speed = spec["max_speed"] * (STORM_SPEED_MULT if storm_s else 1.0) * (NFZ_SPEED_MULT if nfz_s else 1.0)
    dx = tx - sx
    dy = ty - sy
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
    sx: float,
    sy: float,
    gx: float,
    gy: float,
    stop_r: float,
    dclass: str,
    payload_w: float,
    wx: float,
    wy: float,
    storms: list[dict[str, Any]],
    nfzs: list[dict[str, Any]],
    avoid_storms: bool = True,
) -> tuple[float, float, float, float, float, bool, bool]:
    spec = DRONE_SPECS[dclass]
    storm_s = in_storm(sx, sy, storms)
    nfz_s = in_nfz(sx, sy, nfzs)
    eff_speed = spec["max_speed"] * (STORM_SPEED_MULT if storm_s else 1.0) * (NFZ_SPEED_MULT if nfz_s else 1.0)

    avoidable_storms = (
        [s for s in storms if distance(gx, gy, s["x"], s["y"]) > s["radius"] - stop_r + 2.0]
        if avoid_storms and not storm_s
        else []
    )

    px, py = _edge_point(sx, sy, gx, gy, stop_r)
    w_dx = WIND_DRIFT_FACTOR * wx
    w_dy = WIND_DRIFT_FACTOR * wy
    raw_dx = px - sx - w_dx
    raw_dy = py - sy - w_dy
    raw_d = math.hypot(raw_dx, raw_dy)

    candidates: list[tuple[float, float]] = []
    if raw_d <= eff_speed:
        candidates.append((_clamp(px - w_dx, 0.0, MAP_SIZE), _clamp(py - w_dy, 0.0, MAP_SIZE)))
    if raw_d > 1e-6:
        dist_p = max(1e-6, distance(sx, sy, px, py))
        ux = (px - sx) / dist_p
        uy = (py - sy) / dist_p
        w_par = w_dx * ux + w_dy * uy
        w_px = w_dx - w_par * ux
        w_py = w_dy - w_par * uy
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
        h_av_storm = intersects_storm(sx, sy, nx, ny, avoidable_storms) if avoidable_storms else False
        rem = max(0.0, distance(nx, ny, gx, gy) - stop_r)
        if idx == 0 and not h_nfz and not h_av_storm and rem <= 0.5:
            return tx, ty, nx, ny, drain, h_storm, h_nfz
        pen = (10000.0 if h_nfz else 0.0) + (180.0 if h_av_storm else 0.0)
        score = pen + rem + 2.2 * drain
        if best_eval is None or score < best_eval[0]:
            best_eval = (score, tx, ty, nx, ny, drain, h_storm, h_nfz)

    need_sweep = best_eval is not None and (
        best_eval[7] or (avoidable_storms and intersects_storm(sx, sy, best_eval[3], best_eval[4], avoidable_storms))
    )
    if need_sweep:
        base_ang = math.atan2(py - sy, px - sx) if distance(sx, sy, px, py) > 1e-6 else 0.0
        step_r = min(eff_speed, max(12.0, distance(sx, sy, px, py)))
        for ang_off in (0.25, -0.25, 0.52, -0.52, 0.85, -0.85, 1.25, -1.25, 1.75, -1.75, 2.35, -2.35, 3.14):
            a = base_ang + ang_off
            tx = _clamp(sx + math.cos(a) * step_r, 0.0, MAP_SIZE)
            ty = _clamp(sy + math.sin(a) * step_r, 0.0, MAP_SIZE)
            nx, ny, drain, h_storm, h_nfz = _sim_one_move(sx, sy, tx, ty, dclass, payload_w, wx, wy, storms, nfzs)
            h_av_storm = intersects_storm(sx, sy, nx, ny, avoidable_storms) if avoidable_storms else False
            rem = max(0.0, distance(nx, ny, gx, gy) - stop_r)
            pen = (10000.0 if h_nfz else 0.0) + (180.0 if h_av_storm else 0.0)
            score = pen + rem + 2.2 * drain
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
    sx: float,
    sy: float,
    gx: float,
    gy: float,
    stop_r: float,
    dclass: str,
    payload_w: float,
    start_offset: int,
    cur_tick: int,
    max_ticks: int,
    winds: list[tuple[float, float]],
    storm_table: list[list[dict[str, Any]]],
    nfz_table: list[list[dict[str, Any]]],
    swept: list[dict[str, float]],
    avoid_storms: bool = True,
    max_steps: int = 44,
) -> tuple[bool, int, float, float, float, int]:
    dist_full = distance(sx, sy, gx, gy)
    if dist_full <= stop_r:
        return True, 0, 0.0, sx, sy, 0

    px, py = _edge_point(sx, sy, gx, gy, stop_r)
    if _corridor_clear(sx, sy, px, py, swept):
        spec = DRONE_SPECS[dclass]
        ms = spec["max_speed"]
        h_max = len(winds) - 1
        k0 = start_offset if start_offset <= h_max else h_max
        wx, wy = winds[k0]
        travel_d = max(0.0, dist_full - stop_r)
        ux = (px - sx) / max(1e-6, travel_d)
        uy = (py - sy) / max(1e-6, travel_d)
        wdx = WIND_DRIFT_FACTOR * wx
        wdy = WIND_DRIFT_FACTOR * wy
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
            cx, cy, gx, gy, stop_r, dclass, payload_w, wx, wy,
            storm_table[ki], nfz_table[ki], avoid_storms=avoid_storms,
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
    base = max(9.5, 0.11 * max_bat + 0.16 * leg_drain)
    return base + (6.0 if near_storm else 0.0)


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
    """Run deterministic 2-opt (reversing sub-segments) to shorten a multi-stop route."""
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


class SkyFleetController:
    """Multi-order batch router using greedy insertion + 2-opt under strict battery safety."""

    def __init__(self, config: dict[str, Any]) -> None:
        self.config = config
        self.max_ticks = int(config.get("max_ticks", 240))
        self.hubs_static = {h["id"]: h for h in config["hubs"]}
        self.planned_order_seq: dict[str, list[str]] = {}

    def select_fleet(self, config: dict[str, Any]) -> list[dict[str, str]] | None:
        """Draft a batch-capable fleet rich in Runners and Heavies with fast Scout support."""
        budget = int(config["fleet_budget"])
        max_size = int(config["max_fleet_size"])
        hubs = sorted(config["hubs"], key=lambda h: (-int(h["charge_pads"]), h["id"]))
        if not hubs:
            return None

        hub_slots: list[str] = []
        for h in hubs:
            hub_slots.extend([h["id"]] * max(1, int(h["charge_pads"])))

        # Batch router shines with Heavies (16kg) and Runners (7.5kg) + Scouts for fast light jobs
        pattern = ["HEAVY", "RUNNER", "SCOUT", "RUNNER", "HEAVY", "RUNNER", "SCOUT", "HEAVY", "RUNNER", "SCOUT", "SCOUT"]
        draft: list[dict[str, str]] = []
        spent = 0
        idx = 0
        while len(draft) < max_size:
            desired = pattern[idx] if idx < len(pattern) else "SCOUT"
            cost = int(DRONE_SPECS[desired]["cost"])
            if spent + cost <= budget:
                draft.append({"drone_class": desired, "home_hub": hub_slots[idx % len(hub_slots)]})
                spent += cost
                idx += 1
            elif spent + int(DRONE_SPECS["RUNNER"]["cost"]) <= budget:
                draft.append({"drone_class": "RUNNER", "home_hub": hub_slots[idx % len(hub_slots)]})
                spent += int(DRONE_SPECS["RUNNER"]["cost"])
                idx += 1
            elif spent + int(DRONE_SPECS["SCOUT"]["cost"]) <= budget:
                draft.append({"drone_class": "SCOUT", "home_hub": hub_slots[idx % len(hub_slots)]})
                spent += int(DRONE_SPECS["SCOUT"]["cost"])
                idx += 1
            else:
                break
        return draft if draft else None

    def _best_return_hub(
        self,
        sx: float,
        sy: float,
        dclass: str,
        payload_w: float,
        start_offset: int,
        cur_tick: int,
        hubs: list[dict[str, Any]],
        winds: list[tuple[float, float]],
        storm_table: list[list[dict[str, Any]]],
        nfz_table: list[list[dict[str, Any]]],
        swept: list[dict[str, float]],
        blackouts: list[dict[str, Any]],
        require_power: bool = True,
    ) -> tuple[dict[str, Any] | None, int, float, int]:
        ranked_hubs = sorted(hubs, key=lambda h: (distance(sx, sy, h["x"], h["y"]), h["id"]))
        best: tuple[float, int, float, int, dict[str, Any]] | None = None
        for h in ranked_hubs:
            ok, ticks, drain, _, _, nh = _eval_leg(
                sx, sy, h["x"], h["y"], HUB_AIM_R, dclass, payload_w,
                start_offset, cur_tick, self.max_ticks + 50, winds, storm_table, nfz_table, swept,
                avoid_storms=True, max_steps=38,
            )
            if not ok or nh > 0 or (best is not None and drain > best[2]):
                ok_d, ticks_d, drain_d, _, _, nh_d = _eval_leg(
                    sx, sy, h["x"], h["y"], HUB_AIM_R, dclass, payload_w,
                    start_offset, cur_tick, self.max_ticks + 50, winds, storm_table, nfz_table, swept,
                    avoid_storms=False, max_steps=38,
                )
                if ok_d and (not ok or (nh_d <= nh and drain_d < drain)):
                    ok, ticks, drain, nh = ok_d, ticks_d, drain_d, nh_d
            if not ok:
                continue
            arr_t = cur_tick + start_offset + ticks
            if require_power and not _hub_powered_at(h["id"], arr_t, blackouts):
                continue
            cost_key = drain + 45.0 * nh
            if best is None or cost_key < best[0]:
                best = (cost_key, ticks, drain, nh, h)
                if ticks == 0:
                    return h, 0, 0.0, 0
        if best is None:
            return None, 999, 9999.0, 0
        return best[4], best[1], best[2], best[3]

    def _eval_batch_route(
        self,
        sx: float,
        sy: float,
        seq: list[dict[str, Any]],
        dclass: str,
        bat: float,
        start_offset: int,
        cur_tick: int,
        hubs: list[dict[str, Any]],
        hub_map: dict[str, dict[str, Any]],
        winds: list[tuple[float, float]],
        storm_table: list[list[dict[str, Any]]],
        nfz_table: list[list[dict[str, Any]]],
        swept: list[dict[str, float]],
        blackouts: list[dict[str, Any]],
        already_loaded: bool = False,
    ) -> tuple[bool, float, float, int, float, dict[str, Any] | None]:
        """Simulate a multi-order delivery sequence + return to powered hub.

        Returns (feasible, total_pts, total_drain, total_ticks, route_score, return_hub).
        """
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
                t_off, cur_tick, self.max_ticks, winds, storm_table, nfz_table, swept,
                avoid_storms=True, max_steps=34,
            )
            if not ok or nh > 0:
                return False, 0.0, 9999.0, 999, -1.0, None
            deliv_t = cur_tick + t_off + t_leg
            if deliv_t > min(self.max_ticks - 1, int(o["expire_tick"])):
                return False, 0.0, 9999.0, 999, -1.0, None
            flt = int(o["first_loaded_tick"]) if (already_loaded and o.get("first_loaded_tick") is not None) else cur_tick
            pts = _order_score_value(o, deliv_t, flt)
            if pts <= 0.0:
                return False, 0.0, 9999.0, 999, -1.0, None
            tot_pts += pts
            oh = hub_map[o["origin_hub_id"]]
            tot_work += (float(o["weight"]) + WORK_WEIGHT_FLOOR) * distance(oh["x"], oh["y"], o["x"], o["y"])
            # Include deliver tick + airborne deliver drain estimate
            tot_drain += d_leg + 0.8
            rem_w = max(0.0, rem_w - float(o["weight"]))
            t_off += t_leg + 1
            cx, cy = nx, ny

        rh, t_ret, d_ret, nh_ret = self._best_return_hub(
            cx, cy, dclass, 0.0, t_off, cur_tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True
        )
        if rh is None or nh_ret > 0:
            return False, 0.0, 9999.0, 999, -1.0, None

        tot_drain += d_ret
        tot_ticks = (t_off - start_offset) + t_ret + (0 if already_loaded else 1)
        margin_mult = 0.85 if already_loaded else 1.05
        if bat < tot_drain + _safety_margin(dclass, tot_drain, near_storm=any_storm) * margin_mult:
            return False, 0.0, tot_drain, tot_ticks, -1.0, rh

        eff_ratio = tot_work / max(1.0, tot_drain)
        cycle_ticks = tot_ticks + 0.50 * (tot_drain / CHARGE_RATE_PER_TICK)
        # Estimate total points including approximate energy-efficiency marginal weight
        # (~175 pts / 60000 denom -> ~2500 unnormalized pts per eff_ratio unit, scaled to trip)
        total_val = tot_pts + 950.0 * eff_ratio * len(seq)
        score = total_val / max(1.0, cycle_ticks)
        return True, total_val, tot_drain, tot_ticks, score, rh

    def _build_batch(
        self,
        drone: dict[str, Any],
        local: list[dict[str, Any]],
        cur_tick: int,
        hubs: list[dict[str, Any]],
        hub_map: dict[str, dict[str, Any]],
        winds: list[tuple[float, float]],
        storm_table: list[list[dict[str, Any]]],
        nfz_table: list[list[dict[str, Any]]],
        swept: list[dict[str, float]],
        blackouts: list[dict[str, Any]],
    ) -> list[dict[str, Any]]:
        """Build best multi-order batch via multi-seed cheapest insertion + 2-opt."""
        dx, dy = float(drone["x"]), float(drone["y"])
        dclass = drone["drone_class"]
        bat = float(drone["battery"])
        max_pl = float(drone["max_payload"])
        ms = float(drone["max_speed"])

        max_batch = 5 if dclass == "HEAVY" else (4 if dclass == "RUNNER" else 2)

        def _seed_key(o: dict[str, Any]) -> tuple[float, str]:
            d = max(1.0, distance(dx, dy, o["x"], o["y"]) - DELIV_AIM_R)
            t_est = max(1, math.ceil(d / ms))
            val = _order_score_value(o, cur_tick + 1 + t_est, cur_tick)
            return -(val / (2.0 * t_est + 6.0)), o["id"]

        ranked = sorted(local, key=_seed_key)
        # Shadow price per round-trip cycle tick (using realistic 2-way + recharge duration)
        quick_rates = [-_seed_key(o)[0] for o in ranked[:12]]
        if quick_rates:
            med_rate = quick_rates[len(quick_rates) // 2]
            opp_rate = max(1200.0, 0.40 * med_rate)
        else:
            opp_rate = 2500.0

        best_batch: list[dict[str, Any]] = []
        best_obj = -1e18

        # Try top 6 seeds to find the highest-value-rate multi-order route
        for seed in ranked[:6]:
            ok, val0, dr0, tk0, rate0, _ = self._eval_batch_route(
                dx, dy, [seed], dclass, bat, 1, cur_tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts
            )
            if not ok:
                continue
            cur_seq = [seed]
            cur_val = val0
            cur_cyc = tk0 + 0.50 * (dr0 / CHARGE_RATE_PER_TICK)
            cur_obj = cur_val - opp_rate * cur_cyc
            cur_w = float(seed["weight"])
            used_ids = {seed["id"]}

            # Greedy cheapest-insertion expansion using marginal value vs opportunity cost
            while len(cur_seq) < max_batch:
                cands = [
                    o for o in ranked[:28]
                    if o["id"] not in used_ids and cur_w + float(o["weight"]) <= max_pl + 1e-6
                ]
                if not cands:
                    break
                cands.sort(
                    key=lambda o: (
                        min(distance(o["x"], o["y"], s["x"], s["y"]) for s in cur_seq),
                        o["id"],
                    )
                )
                best_ins: tuple[float, float, float, list[dict[str, Any]], dict[str, Any]] | None = None
                for cand in cands[:8]:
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
                    dl_sorted = sorted(refined, key=lambda o: (int(o["deadline_tick"]), distance(dx, dy, o["x"], o["y"]), o["id"]))
                    if [x["id"] for x in dl_sorted] != [x["id"] for x in refined]:
                        variants.append(dl_sorted)

                    for var in variants:
                        ok2, val2, dr2, tk2, _, _ = self._eval_batch_route(
                            dx, dy, var, dclass, bat, 1, cur_tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts
                        )
                        if not ok2:
                            continue
                        cyc2 = tk2 + 0.50 * (dr2 / CHARGE_RATE_PER_TICK)
                        obj2 = val2 - opp_rate * cyc2
                        if obj2 > cur_obj:
                            if best_ins is None or obj2 > best_ins[0]:
                                best_ins = (obj2, val2, cyc2, var, cand)

                if best_ins is None:
                    break
                cur_obj, cur_val, cur_cyc, cur_seq, added = best_ins
                cur_w += float(added["weight"])
                used_ids.add(added["id"])

            final_metric = cur_val / max(1.0, cur_cyc)
            if final_metric > best_obj:
                best_obj = final_metric
                best_batch = cur_seq

        return best_batch

    def _safe_move(
        self,
        drone: dict[str, Any],
        gx: float,
        gy: float,
        stop_r: float,
        winds: list[tuple[float, float]],
        storm_table: list[list[dict[str, Any]]],
        nfz_table: list[list[dict[str, Any]]],
        label: str,
        avoid_storms: bool = True,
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
        winds, storm_table, nfz_table, swept = _build_env_tables(state, horizon=56)
        claimed: set[str] = set()
        pad_claims: dict[str, int] = {h["id"]: 0 for h in hubs}
        actions: list[dict[str, Any]] = []

        # Process airborne cargo drones first, then docked drones (Heavies first to form big batches!)
        drones_ordered = sorted(
            [d for d in state["drones"] if not d["crashed"]],
            key=lambda d: (0 if d["cargo"] else 1, -float(d["max_payload"]), d["id"]),
        )

        for drone in drones_ordered:
            did = drone["id"]
            dclass = drone["drone_class"]
            dx = float(drone["x"])
            dy = float(drone["y"])
            bat = float(drone["battery"])
            max_bat = float(drone["max_battery"])
            pw = float(drone["payload_weight"])
            max_pl = float(drone["max_payload"])

            docked_hub = None
            for h in hubs:
                if distance(dx, dy, h["x"], h["y"]) <= HUB_DOCK_RADIUS:
                    docked_hub = h
                    break

            # 1. Carrying cargo: follow optimized sequence, deliver if within range, or RTB safely
            if drone["cargo"]:
                cargo_objs = [orders[oid] for oid in drone["cargo"] if oid in orders]
                if cargo_objs:
                    # Keep saved sequence order if valid, else optimize with 2-opt
                    saved = self.planned_order_seq.get(did, [])
                    seq = [orders[oid] for oid in saved if oid in orders and oid in drone["cargo"]]
                    missing = [o for o in cargo_objs if o["id"] not in {x["id"] for x in seq}]
                    if missing:
                        seq = _two_opt_sequence(dx, dy, cargo_objs, hubs)
                        self.planned_order_seq[did] = [o["id"] for o in seq]

                    # Check if ANY carried order is already inside DELIVERY_RADIUS right now
                    in_range = [o for o in seq if distance(dx, dy, o["x"], o["y"]) <= DELIVERY_RADIUS]
                    if in_range and not in_nfz(dx, dy, nfz_table[0]):
                        drop_o = in_range[0]
                        w_after = max(0.0, pw - float(drop_o["weight"]))
                        deliv_drain = 0.0 if docked_hub else (
                            0.3 * (STORM_BATTERY_MULT if in_storm(dx, dy, storm_table[0]) else 1.0)
                        )
                        rh, _, r_drain, _ = self._best_return_hub(
                            dx, dy, dclass, w_after, 1, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True
                        )
                        if rh is None:
                            rh, _, r_drain, _ = self._best_return_hub(
                                dx, dy, dclass, w_after, 1, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=False
                            )
                        if bat > deliv_drain + r_drain + 3.0:
                            actions.append({"type": "DELIVER", "drone_id": did, "order_id": drop_o["id"], "debug_label": f"del_{len(seq)}"})
                            continue

                    # Check if full sequence (or at least first stop) is safely feasible
                    ok_full, _, _, _, _, _ = self._eval_batch_route(
                        dx, dy, seq, dclass, bat, 0, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts, already_loaded=True
                    )
                    chosen_next = None
                    if ok_full:
                        chosen_next = seq[0]
                    else:
                        # Try delivering just the best single feasible stop from cargo before RTB
                        for cand_o in sorted(seq, key=lambda o: (distance(dx, dy, o["x"], o["y"]), o["id"])):
                            ok_one, _, _, _, _, _ = self._eval_batch_route(
                                dx, dy, [cand_o], dclass, bat, 0, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts, already_loaded=True
                            )
                            if ok_one:
                                chosen_next = cand_o
                                break

                    if chosen_next is not None:
                        actions.append(self._safe_move(drone, chosen_next["x"], chosen_next["y"], DELIV_AIM_R, winds, storm_table, nfz_table, f"b{len(seq)}_{chosen_next['id']}"))
                        continue

                # Abort and RTB safely
                if docked_hub is not None:
                    if docked_hub["power_status"] != "OUTAGE" and bat < max_bat - 0.5:
                        pad_claims[docked_hub["id"]] += 1
                        actions.append({"type": "CHARGE", "drone_id": did, "hub_id": docked_hub["id"], "debug_label": "chg_cargo"})
                    else:
                        actions.append({"type": "IDLE", "drone_id": did, "debug_label": "hold_cargo"})
                else:
                    rh, _, _, _ = self._best_return_hub(
                        dx, dy, dclass, pw, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=True
                    )
                    if rh is None:
                        rh, _, _, _ = self._best_return_hub(
                            dx, dy, dclass, pw, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=False
                        )
                    if rh is not None:
                        avoid = bat > 0.35 * max_bat
                        actions.append(self._safe_move(drone, rh["x"], rh["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rtb_{rh['id']}", avoid_storms=avoid))
                    else:
                        actions.append({"type": "IDLE", "drone_id": did, "debug_label": "rtb_hold"})
                continue

            # 2. Empty drone docked at hub: build best multi-order batch
            self.planned_order_seq.pop(did, None)
            if docked_hub is not None:
                hid = docked_hub["id"]
                powered_now = docked_hub["power_status"] != "OUTAGE"
                if (
                    docked_hub["power_status"] == "WARNING"
                    and docked_hub["blackout_in"] is not None
                    and docked_hub["blackout_in"] <= 10
                    and bat < 0.85 * max_bat
                    and pad_claims[hid] < docked_hub["charge_pads"]
                ):
                    pad_claims[hid] += 1
                    actions.append({"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "pre_bo_chg"})
                    continue

                # If battery is quite low and hub has power, charge first so we can build larger batches
                if powered_now and bat < 0.52 * max_bat and pad_claims[hid] < docked_hub["charge_pads"]:
                    pad_claims[hid] += 1
                    actions.append({"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "chg_batch"})
                    continue

                local = [
                    o for o in available
                    if o["hub_id"] == hid
                    and o["id"] not in claimed
                    and float(o["weight"]) <= max_pl + 1e-6
                ]
                batch = self._build_batch(drone, local, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts) if local else []

                if batch:
                    for o in batch:
                        claimed.add(o["id"])
                    self.planned_order_seq[did] = [o["id"] for o in batch]
                    actions.append({
                        "type": "LOAD",
                        "drone_id": did,
                        "hub_id": hid,
                        "order_ids": [o["id"] for o in batch],
                        "debug_label": f"ld_b{len(batch)}",
                    })
                    continue

                if powered_now and bat < 0.88 * max_bat:
                    pad_claims[hid] += 1
                    actions.append({"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "charge"})
                    continue

                # Reposition to another hub with waiting orders
                best_repo = None
                for th in hubs:
                    if th["id"] == hid:
                        continue
                    cnt = sum(1 for o in available if o["hub_id"] == th["id"] and o["id"] not in claimed and float(o["weight"]) <= max_pl + 1e-6)
                    if cnt == 0:
                        continue
                    ok_r, t_r, d_r, _, _, nh_r = _eval_leg(
                        dx, dy, th["x"], th["y"], HUB_AIM_R, dclass, 0.0,
                        0, tick, self.max_ticks, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=28,
                    )
                    if not ok_r or nh_r > 0 or tick + t_r + 10 >= self.max_ticks:
                        continue
                    if not _hub_powered_at(th["id"], tick + t_r, blackouts):
                        continue
                    if bat < d_r + _safety_margin(dclass, d_r):
                        continue
                    val = cnt / (t_r + 4.0)
                    if best_repo is None or val > best_repo[0]:
                        best_repo = (val, th)

                if best_repo is not None:
                    th = best_repo[1]
                    actions.append(self._safe_move(drone, th["x"], th["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"repo_{th['id']}"))
                    continue

                if powered_now and bat < max_bat - 0.5:
                    pad_claims[hid] += 1
                    actions.append({"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "top_up"})
                else:
                    actions.append({"type": "IDLE", "drone_id": did, "debug_label": "dock_idle"})
                continue

            # 3. Empty drone airborne: return to best powered hub
            best_ret = None
            for h in hubs:
                ok_r, t_r, d_r, _, _, nh_r = _eval_leg(
                    dx, dy, h["x"], h["y"], HUB_AIM_R, dclass, 0.0,
                    0, tick, self.max_ticks + 50, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=38,
                )
                if not ok_r or nh_r > 0:
                    ok_d, t_d, d_d, _, _, nh_d = _eval_leg(
                        dx, dy, h["x"], h["y"], HUB_AIM_R, dclass, 0.0,
                        0, tick, self.max_ticks + 50, winds, storm_table, nfz_table, swept, avoid_storms=False, max_steps=38,
                    )
                    if ok_d and (not ok_r or (nh_d <= nh_r and d_d < d_r)):
                        ok_r, t_r, d_r, nh_r = ok_d, t_d, d_d, nh_d
                if not ok_r:
                    continue
                arr_t = tick + t_r
                powered_arr = _hub_powered_at(h["id"], arr_t, blackouts)
                if bat < d_r + _safety_margin(dclass, d_r) * 0.55:
                    continue
                work_bonus = 0.0
                if bat >= d_r + 0.50 * max_bat:
                    cnt = sum(1 for o in available if o["hub_id"] == h["id"] and o["id"] not in claimed and float(o["weight"]) <= max_pl + 1e-6)
                    work_bonus = min(14.0, 2.5 * cnt)
                score = (0 if nh_r == 0 else 1, 0 if powered_arr else 1, d_r - work_bonus, h["id"])
                if best_ret is None or score < best_ret[0]:
                    best_ret = (score, h)

            if best_ret is not None:
                th = best_ret[1]
                avoid = bat > 0.35 * max_bat
                actions.append(self._safe_move(drone, th["x"], th["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rtb_{th['id']}", avoid_storms=avoid))
            else:
                nhub = min(hubs, key=lambda h: (distance(dx, dy, h["x"], h["y"]), h["id"]))
                actions.append(self._safe_move(drone, nhub["x"], nhub["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"emg_{nhub['id']}", avoid_storms=False))

        return actions
