"""Zone Fleet controller for Decode the Storm.

Strategy 6 (`zone_fleet`):
- Partitions the fleet across hub sectors proportionally to charge pads at tick 0
  and dynamically rebalances drone-to-hub assignments every 10 ticks based on
  live weighted order demand, pad availability, and hub power blackouts.
- Drones prioritize orders inside their assigned sector and return to their sector
  hub when safe, minimizing deadhead flights and pad contention.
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
    """Hub-sector partitioned fleet with dynamic demand & blackout rebalancing."""

    def __init__(self, config: dict[str, Any]) -> None:
        self.config = config
        self.max_ticks = int(config.get("max_ticks", 240))
        self.hubs_static = {h["id"]: h for h in config["hubs"]}
        self.drone_sector: dict[str, str] = {}
        self.planned_order_seq: dict[str, list[str]] = {}
        # Initialize each drone's home sector from its spawn position
        for d in config.get("drones", []):
            nh = min(config["hubs"], key=lambda h: (distance(d["x"], d["y"], h["x"], h["y"]), h["id"]))
            self.drone_sector[d["id"]] = nh["id"]

    def select_fleet(self, config: dict[str, Any]) -> list[dict[str, str]] | None:
        """Draft evenly across hub sectors weighted by charge pads and map spread."""
        budget = int(config["fleet_budget"])
        max_size = int(config["max_fleet_size"])
        hubs = sorted(config["hubs"], key=lambda h: (-int(h["charge_pads"]), h["id"]))
        if not hubs:
            return None

        c_s, c_r, c_h = int(DRONE_SPECS["SCOUT"]["cost"]), int(DRONE_SPECS["RUNNER"]["cost"]), int(DRONE_SPECS["HEAVY"]["cost"])
        is_frontier = _map_frontier_score(hubs) > 495.0
        total_pads = sum(int(h["charge_pads"]) for h in hubs)
        pad_tight = total_pads <= max(4, len(hubs) + 1)

        min_h = 2 if budget >= 750 else (1 if budget >= 450 else 0)
        max_h = min(3 if (is_frontier or budget >= 1020) else 2, budget // c_h)
        min_r = 3 if (is_frontier and budget >= 850) else (2 if budget >= 680 else 1)
        max_s = 3 if is_frontier else 4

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
                w_s = 0.92 if (is_frontier or pad_tight) else 1.06
                w_r = 1.40 if (is_frontier or pad_tight) else 1.30
                w_h = 1.56 if (is_frontier or pad_tight) else 1.38
                score = nh * w_h + nr * w_r + ns * w_s + 0.003 * cost
                cand = (round(score, 6), nh + nr + ns, nr, nh)
                if best_combo is None or cand > best_combo:
                    best_combo = cand

        if best_combo is None:
            return [{"drone_class": "RUNNER", "home_hub": hubs[0]["id"]}]
        _, n_tot, nr, nh = best_combo
        ns = n_tot - nh - nr

        classes = ["HEAVY"] * nh + ["RUNNER"] * nr + ["SCOUT"] * ns
        draft: list[dict[str, str]] = []
        hub_counts: dict[str, int] = {h["id"]: 0 for h in hubs}
        for dclass in classes:
            chosen_h = min(hubs, key=lambda h: (hub_counts[h["id"]] / max(1, int(h["charge_pads"])), hub_counts[h["id"]], h["id"]))["id"]
            hub_counts[chosen_h] += 1
            draft.append({"drone_class": dclass, "home_hub": chosen_h})
        return draft

    def _rebalance_sectors(self, state: dict[str, Any], available: list[dict[str, Any]]) -> None:
        """Dynamically shift empty drones' hub sectors as demand or blackouts evolve."""
        hubs = state["hubs"]
        if len(hubs) <= 1:
            return
        demand: dict[str, float] = {h["id"]: 50.0 for h in hubs}
        for o in available:
            demand[o["hub_id"]] = demand.get(o["hub_id"], 0.0) + float(o["base_reward"]) * PRIORITY_WEIGHT.get(o["priority"], 1.0)

        # Penalize hubs in outage or imminent outage for sector home-basing
        for h in hubs:
            if h["power_status"] == "OUTAGE":
                demand[h["id"]] *= 0.25
            elif h["power_status"] == "WARNING" and (h["blackout_in"] or 99) <= 12:
                demand[h["id"]] *= 0.55

        alive = [d for d in state["drones"] if not d["crashed"]]
        sec_counts: dict[str, int] = {h["id"]: 0 for h in hubs}
        for d in alive:
            sec = self.drone_sector.get(d["id"], hubs[0]["id"])
            sec_counts[sec] = sec_counts.get(sec, 0) + 1

        # Reassign at most 2 idle/empty drones per rebalance wave from over-served to under-served sectors
        moves = 0
        for d in sorted(alive, key=lambda x: x["id"]):
            if moves >= 2 or d["cargo"]:
                continue
            cur_h = self.drone_sector.get(d["id"], hubs[0]["id"])
            if sec_counts.get(cur_h, 0) <= 1 and demand.get(cur_h, 0.0) > 120.0:
                continue
            cur_ratio = demand.get(cur_h, 1.0) / max(1, sec_counts.get(cur_h, 1))
            best_h = max(hubs, key=lambda h: (demand.get(h["id"], 1.0) / (sec_counts.get(h["id"], 0) + 0.8), h["charge_pads"], h["id"]))
            best_ratio = demand.get(best_h["id"], 1.0) / (sec_counts.get(best_h["id"], 0) + 0.8)
            if best_h["id"] != cur_h and best_ratio > cur_ratio * 1.65:
                sec_counts[cur_h] -= 1
                sec_counts[best_h["id"]] = sec_counts.get(best_h["id"], 0) + 1
                self.drone_sector[d["id"]] = best_h["id"]
                moves += 1

    def _best_return_hub(
        self, sx: float, sy: float, dclass: str, payload_w: float, start_offset: int, cur_tick: int,
        hubs: list[dict[str, Any]], winds: list[tuple[float, float]],
        storm_table: list[list[dict[str, Any]]], nfz_table: list[list[dict[str, Any]]],
        swept: list[dict[str, float]], blackouts: list[dict[str, Any]],
        preferred_hub_id: str | None = None, require_power: bool = True,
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
            # Slight sector affinity bonus if returning to own sector hub is nearly as cheap
            sec_bonus = -5.0 if (preferred_hub_id is not None and h["id"] == preferred_hub_id) else 0.0
            cost_key = drain + 45.0 * nh + sec_bonus
            if best is None or cost_key < best[0]:
                best = (cost_key, ticks, drain, nh, av, h)
                if ticks == 0 and h["id"] == preferred_hub_id:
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
        blackouts: list[dict[str, Any]], sector_hub_id: str, already_loaded: bool = False,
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
            # Bonus if drop point lies in our sector (nearest hub == sector_hub_id)
            nearest_h = min(hubs, key=lambda h: (distance(o["x"], o["y"], h["x"], h["y"]), h["id"]))["id"]
            if nearest_h == sector_hub_id:
                pts *= 1.12
            tot_pts += pts
            oh = hub_map[o["origin_hub_id"]]
            tot_work += (float(o["weight"]) + WORK_WEIGHT_FLOOR) * distance(oh["x"], oh["y"], o["x"], o["y"])
            tot_drain += d_leg + 0.8
            rem_w = max(0.0, rem_w - float(o["weight"]))
            t_off += t_leg + 1
            cx, cy = nx, ny

        rh, t_ret, d_ret, nh_ret, _ = self._best_return_hub(
            cx, cy, dclass, 0.0, t_off, cur_tick, hubs, winds, storm_table, nfz_table, swept, blackouts,
            preferred_hub_id=sector_hub_id, require_power=True,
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

        if tick % 10 == 0:
            self._rebalance_sectors(state, available)

        claimed: set[str] = set()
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

        # PHASE 1: Drones with cargo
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
            sec_h = self.drone_sector.get(did, hubs[0]["id"])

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
                    rh, _, r_drain, _, _ = self._best_return_hub(dx, dy, dclass, w_after, 1, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, preferred_hub_id=sec_h, require_power=True)
                    if rh is None:
                        rh, _, r_drain, _, _ = self._best_return_hub(dx, dy, dclass, w_after, 1, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=False)
                    if bat > deliv_drain + r_drain + 3.0:
                        actions[did] = {"type": "DELIVER", "drone_id": did, "order_id": drop_o["id"], "debug_label": "deliver"}
                        continue

                ok_full, _, _, _ = self._eval_trip(dx, dy, seq, dclass, bat, 0, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts, sec_h, already_loaded=True)
                target_o = seq[0] if ok_full else None
                if target_o is None:
                    for cand_o in seq:
                        ok_1, _, _, _ = self._eval_trip(dx, dy, [cand_o], dclass, bat, 0, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts, sec_h, already_loaded=True)
                        if ok_1:
                            target_o = cand_o
                            break

                if target_o is not None:
                    act = self._safe_move(drone, target_o["x"], target_o["y"], DELIV_AIM_R, winds, storm_table, nfz_table, f"z_{target_o['id']}")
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
                rh, _, r_dr_p, _, pref_av = self._best_return_hub(dx, dy, dclass, pw, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, preferred_hub_id=sec_h, require_power=True)
                if rh is None or r_dr_p > bat - 3.0:
                    rh, _, _, _, pref_av = self._best_return_hub(dx, dy, dclass, pw, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=False)
                if rh is not None:
                    actions[did] = self._safe_move(drone, rh["x"], rh["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rtb_{rh['id']}", avoid_storms=pref_av)
                else:
                    actions[did] = {"type": "IDLE", "drone_id": did, "debug_label": "rtb_hold"}

        # PHASE 2: Sector recon scan
        for rz in sorted(recon_zones, key=lambda r: (-int(r.get("hidden_order_count", 0)), r["id"])):
            if int(rz.get("hidden_order_count", 0)) <= 0:
                continue
            rz_sec = min(hubs, key=lambda h: (distance(rz["x"], rz["y"], h["x"], h["y"]), h["id"]))["id"]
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
                sc = t_r + (0.0 if self.drone_sector.get(d["id"]) == rz_sec else 4.0) + (0.0 if d["drone_class"] == "SCOUT" else 5.0)
                if best_sc is None or sc < best_sc[0]:
                    best_sc = (sc, d, sr)
            if best_sc is not None:
                _, sd, sr = best_sc
                actions[sd["id"]] = self._safe_move(sd, rz["x"], rz["y"], sr, winds, storm_table, nfz_table, f"rz_{rz['id']}")

        # PHASE 3: Empty docked drones operate in current hub (preferring own sector, migrating if rebalanced!)
        for drone in sorted([d for d in alive if d["id"] not in actions and docked_map[d["id"]] is not None], key=lambda d: (float(d["max_payload"]), d["id"])):
            did = drone["id"]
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
            sec_h = self.drone_sector.get(did, hid)
            powered_now = dh["power_status"] != "OUTAGE"

            if dh["power_status"] == "WARNING" and (dh["blackout_in"] or 99) <= 10 and bat < 0.85 * max_bat and pad_claims[hid] < int(dh["charge_pads"]):
                pad_claims[hid] += 1
                actions[did] = {"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "pre_bo_chg"}
                continue

            # Pick best local single or 2-order batch at current hub
            local = [o for o in available if o["hub_id"] == hid and o["id"] not in claimed and float(o["weight"]) <= max_pl + 1e-6]
            local.sort(key=lambda o: (-_order_score_value(o, tick + 1 + max(1, math.ceil(distance(dx, dy, o["x"], o["y"]) / ms)), tick) / (2.0 * max(1, math.ceil(distance(dx, dy, o["x"], o["y"]) / ms)) + 6.0), o["id"]))

            best_trip: tuple[float, list[dict[str, Any]]] | None = None
            for o1 in local[:8]:
                ok1, r1, _, _ = self._eval_trip(dx, dy, [o1], dclass, bat, 1, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts, sec_h)
                if not ok1:
                    continue
                if best_trip is None or r1 > best_trip[0]:
                    best_trip = (r1, [o1])
                partners = [o2 for o2 in local[:16] if o2["id"] != o1["id"] and float(o1["weight"]) + float(o2["weight"]) <= max_pl + 1e-6]
                partners.sort(key=lambda o2: (distance(o1["x"], o1["y"], o2["x"], o2["y"]), o2["id"]))
                for o2 in partners[:3]:
                    ok2, r2, _, _ = self._eval_trip(dx, dy, [o1, o2], dclass, bat, 1, tick, hubs, hub_map, winds, storm_table, nfz_table, swept, blackouts, sec_h)
                    if ok2 and r2 * 1.05 > best_trip[0]:
                        best_trip = (r2 * 1.05, [o1, o2])

            if best_trip is not None:
                seq = best_trip[1]
                for o in seq:
                    claimed.add(o["id"])
                self.planned_order_seq[did] = [o["id"] for o in seq]
                actions[did] = {"type": "LOAD", "drone_id": did, "hub_id": hid, "order_ids": [o["id"] for o in seq], "debug_label": f"z_ld{len(seq)}"}
                continue

            if powered_now and bat < 0.85 * max_bat and (pad_claims[hid] < int(dh["charge_pads"]) or bat < 0.55 * max_bat):
                pad_claims[hid] += 1
                actions[did] = {"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "charge"}
                continue

            # If drone is outside its assigned sector (e.g., after rebalancing), fly to its sector hub if safe!
            if sec_h != hid:
                th = hub_map[sec_h]
                ok_r, t_r, d_r, _, _, nh_r = _eval_leg(dx, dy, th["x"], th["y"], HUB_AIM_R, dclass, 0.0, 0, tick, self.max_ticks, winds, storm_table, nfz_table, swept, avoid_storms=True, max_steps=28)
                if ok_r and nh_r == 0 and tick + t_r + 10 < self.max_ticks and _hub_powered_at(sec_h, tick + t_r, blackouts) and bat >= d_r + _safety_margin(dclass, d_r):
                    actions[did] = self._safe_move(drone, th["x"], th["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"sec_{sec_h}")
                    continue

            if powered_now and bat < max_bat - 0.5:
                pad_claims[hid] += 1
                actions[did] = {"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "top_up"}
            else:
                actions[did] = {"type": "IDLE", "drone_id": did, "debug_label": "dock_idle"}

        # PHASE 4: Airborne empty drones return toward their sector hub (or nearest powered hub)
        for drone in alive:
            did = drone["id"]
            if did in actions:
                continue
            dclass = drone["drone_class"]
            dx, dy = float(drone["x"]), float(drone["y"])
            bat = float(drone["battery"])
            sec_h = self.drone_sector.get(did, hubs[0]["id"])
            rh, _, r_dr_p, _, pref_av = self._best_return_hub(dx, dy, dclass, 0.0, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, preferred_hub_id=sec_h, require_power=True)
            if rh is None or r_dr_p > bat - 3.0:
                rh, _, _, _, pref_av = self._best_return_hub(dx, dy, dclass, 0.0, 0, tick, hubs, winds, storm_table, nfz_table, swept, blackouts, require_power=False)
            if rh is not None:
                actions[did] = self._safe_move(drone, rh["x"], rh["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rtb_{rh['id']}", avoid_storms=pref_av)
            else:
                nhub = min(hubs, key=lambda h: (distance(dx, dy, h["x"], h["y"]), h["id"]))
                actions[did] = self._safe_move(drone, nhub["x"], nhub["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"emg_{nhub['id']}", avoid_storms=True)

        return [actions[d["id"]] for d in state["drones"] if d["id"] in actions]
