"""Safe Greedy controller for Decode the Storm.

Strategy 1 (`safe_greedy`):
- Picks the best nearby feasible single order (priority + proximity) per drone.
- Precomputes wind-coupled storm trajectories once per tick for fast exact-physics
  rollout validation.
- Enforces strict battery reserve with wind, storm, NFZ, and blackout awareness
  so drones never crash or enter active NFZs.
- Never loads orders that cannot be delivered by tick 239 (or before expiry).
"""

from __future__ import annotations

import math
from typing import Any

from skyfleet.helpers import (
    DELIVERY_RADIUS,
    DIST_DRAIN_COEFF,
    DRONE_SPECS,
    HUB_DOCK_RADIUS,
    NFZ_EXTRA_DRAIN,
    NFZ_SPEED_MULT,
    STORM_BATTERY_MULT,
    STORM_SPEED_MULT,
    STORM_WIND_COUPLING,
    WEIGHT_DRAIN_COEFF,
    WIND_DRIFT_FACTOR,
    distance,
    in_nfz,
    in_storm,
    intersects_nfz,
    intersects_storm,
)

PRIORITY_RANK = {"CRITICAL": 3, "URGENT": 2, "STANDARD": 1}
MAP_SIZE = 1000.0
HUB_AIM_R = HUB_DOCK_RADIUS - 1.5
DELIV_AIM_R = DELIVERY_RADIUS - 1.5


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _build_env_tables(
    state: dict[str, Any], horizon: int = 48
) -> tuple[list[tuple[float, float]], list[list[dict[str, Any]]], list[list[dict[str, Any]]]]:
    """Precompute wind, storm positions (padded), and active NFZs for tick..tick+horizon."""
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

    # Storm trajectory with wind coupling and conservative surge radius
    cur_storms: list[dict[str, float]] = []
    for s in state["storms"]:
        rad = float(s["radius"])
        target_r = float(s.get("target_radius", rad))
        surge_st = s.get("surge_status", "CALM")
        cur_storms.append({
            "x": float(s["x"]),
            "y": float(s["y"]),
            "vx": float(s["vx"]),
            "vy": float(s["vy"]),
            "r0": rad,
            "r_future": max(rad, target_r) if surge_st in ("WARNING", "SURGE") else rad,
        })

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
        pad = 1.5 if k == 0 else 2.5
        storm_table.append([
            {"x": s["x"], "y": s["y"], "radius": (s["r0"] if k == 0 else s["r_future"]) + pad}
            for s in cur_storms
        ])

    # Active NFZs per future tick
    raw_nfzs = state["no_fly_zones"]
    nfz_table: list[list[dict[str, Any]]] = []
    for k in range(horizon + 1):
        t = cur_tick + k
        pad = 2.0 if k == 0 else 3.0
        act = [
            {"x": float(z["x"]), "y": float(z["y"]), "radius": float(z["radius"]) + pad, "status": "ACTIVE"}
            for z in raw_nfzs
            if z["start_tick"] <= t <= z["end_tick"]
        ]
        nfz_table.append(act)

    return winds, storm_table, nfz_table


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
    """Choose a wind-compensated MOVE target avoiding active NFZs and avoidable storms."""
    spec = DRONE_SPECS[dclass]
    storm_s = in_storm(sx, sy, storms)
    nfz_s = in_nfz(sx, sy, nfzs)
    eff_speed = spec["max_speed"] * (STORM_SPEED_MULT if storm_s else 1.0) * (NFZ_SPEED_MULT if nfz_s else 1.0)

    # Ignore storm-avoidance penalty if goal itself is inside a storm (must enter to dock/deliver)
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

    # Only sweep angles if direct aim hit NFZ or an avoidable storm
    need_sweep = best_eval is not None and (best_eval[7] or (avoidable_storms and intersects_storm(sx, sy, best_eval[3], best_eval[4], avoidable_storms)))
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


def _simulate_leg(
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
    avoid_storms: bool = True,
    max_steps: int = 42,
) -> tuple[bool, int, float, float, float, int]:
    """Fast exact-physics rollout using precomputed environment tables."""
    cx, cy = sx, sy
    if distance(cx, cy, gx, gy) <= stop_r:
        return True, 0, 0.0, cx, cy, 0
    total_drain = 0.0
    nfz_hits = 0
    h_max = len(winds) - 1
    for step in range(1, max_steps + 1):
        k = start_offset + step - 1
        if cur_tick + k >= max_ticks:
            return False, step, total_drain, cx, cy, nfz_hits
        ki = k if k <= h_max else h_max
        wx, wy = winds[ki]
        st = storm_table[ki]
        nz = nfz_table[ki]
        _, _, nx, ny, drain, _, h_nfz = _choose_steering_target(
            cx, cy, gx, gy, stop_r, dclass, payload_w, wx, wy, st, nz, avoid_storms=avoid_storms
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


def _safety_margin(dclass: str, leg_drain: float) -> float:
    max_bat = float(DRONE_SPECS[dclass]["max_battery"])
    return max(9.0, 0.10 * max_bat + 0.15 * leg_drain)


class SkyFleetController:
    """Safe greedy single-order controller with strict exact-physics safety."""

    def __init__(self, config: dict[str, Any]) -> None:
        self.config = config
        self.max_ticks = int(config.get("max_ticks", 240))
        self.hubs_static = {h["id"]: h for h in config["hubs"]}

    def select_fleet(self, config: dict[str, Any]) -> list[dict[str, str]] | None:
        """Stateless budget-aware balanced fleet draft placed proportionally to charge pads."""
        budget = int(config["fleet_budget"])
        max_size = int(config["max_fleet_size"])
        hubs = sorted(config["hubs"], key=lambda h: (-int(h["charge_pads"]), h["id"]))
        if not hubs:
            return None

        hub_slots: list[str] = []
        for h in hubs:
            hub_slots.extend([h["id"]] * max(1, int(h["charge_pads"])))

        pattern = ["RUNNER", "SCOUT", "HEAVY", "RUNNER", "SCOUT", "HEAVY", "SCOUT", "RUNNER", "SCOUT", "SCOUT"]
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
        blackouts: list[dict[str, Any]],
        require_power: bool = True,
    ) -> tuple[dict[str, Any] | None, int, float, int, bool]:
        """Find minimum-battery reachable hub (powered at arrival when require_power=True)."""
        ranked_hubs = sorted(hubs, key=lambda h: (distance(sx, sy, h["x"], h["y"]), h["id"]))
        best: tuple[float, int, float, int, bool, dict[str, Any]] | None = None
        for h in ranked_hubs:
            # Try storm-avoiding first, then direct if storm-avoiding fails or costs more
            ok, ticks, drain, _, _, nh = _simulate_leg(
                sx, sy, h["x"], h["y"], HUB_AIM_R, dclass, payload_w,
                start_offset, cur_tick, self.max_ticks + 50, winds, storm_table, nfz_table,
                avoid_storms=True, max_steps=38,
            )
            av = True
            ok_d, ticks_d, drain_d, _, _, nh_d = _simulate_leg(
                sx, sy, h["x"], h["y"], HUB_AIM_R, dclass, payload_w,
                start_offset, cur_tick, self.max_ticks + 50, winds, storm_table, nfz_table,
                avoid_storms=False, max_steps=38,
            )
            if ok_d and (not ok or (nh_d <= nh and drain_d + 0.5 < drain)):
                ok, ticks, drain, nh, av = ok_d, ticks_d, drain_d, nh_d, False
            if not ok:
                continue
            arr_t = cur_tick + start_offset + ticks
            if require_power and not _hub_powered_at(h["id"], arr_t, blackouts):
                continue
            cost_key = drain + 40.0 * nh
            if best is None or cost_key < best[0]:
                best = (cost_key, ticks, drain, nh, av, h)
                if ticks == 0:
                    return h, 0, 0.0, 0, True
        if best is None:
            return None, 999, 9999.0, 0, True
        return best[5], best[1], best[2], best[3], best[4]

    def _safe_move_action(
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
        storms_now = storm_table[0]
        nfzs_now = nfz_table[0]
        tx, ty, nx, ny, drain, _, _ = _choose_steering_target(
            float(drone["x"]), float(drone["y"]), gx, gy, stop_r,
            drone["drone_class"], float(drone["payload_weight"]),
            wx, wy, storms_now, nfzs_now, avoid_storms=avoid_storms,
        )
        bat = float(drone["battery"])
        if bat < drain + 0.05 and avoid_storms:
            # Try direct without storm detour if low on battery
            tx2, ty2, nx2, ny2, drain2, _, h_nfz2 = _choose_steering_target(
                float(drone["x"]), float(drone["y"]), gx, gy, stop_r,
                drone["drone_class"], float(drone["payload_weight"]),
                wx, wy, storms_now, nfzs_now, avoid_storms=False,
            )
            if not h_nfz2 and drain2 < drain:
                tx, ty, nx, ny, drain = tx2, ty2, nx2, ny2, drain2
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
        winds, storm_table, nfz_table = _build_env_tables(state, horizon=48)
        claimed: set[str] = set()
        pad_claims: dict[str, int] = {h["id"]: 0 for h in hubs}
        actions: list[dict[str, Any]] = []

        for drone in state["drones"]:
            if drone["crashed"]:
                continue
            did = drone["id"]
            dclass = drone["drone_class"]
            dx = float(drone["x"])
            dy = float(drone["y"])
            bat = float(drone["battery"])
            max_bat = float(drone["max_battery"])
            pw = float(drone["payload_weight"])

            docked_hub = None
            for h in hubs:
                if distance(dx, dy, h["x"], h["y"]) <= HUB_DOCK_RADIUS:
                    docked_hub = h
                    break

            # 1. Carrying cargo: deliver or RTB safely
            if drone["cargo"]:
                target = orders.get(drone["cargo"][0])
                if target is not None:
                    d_to_drop = distance(dx, dy, target["x"], target["y"])
                    if d_to_drop <= DELIVERY_RADIUS:
                        w_after = max(0.0, pw - float(target["weight"]))
                        deliv_drain = 0.0 if docked_hub else (
                            0.3 * (STORM_BATTERY_MULT if in_storm(dx, dy, storm_table[0]) else 1.0)
                            + (NFZ_EXTRA_DRAIN if in_nfz(dx, dy, nfz_table[0]) else 0.0)
                        )
                        rh, _, r_drain, _, _ = self._best_return_hub(
                            dx, dy, dclass, w_after, 1, tick, hubs, winds, storm_table, nfz_table, blackouts, require_power=True
                        )
                        if rh is None:
                            rh, _, r_drain, _, _ = self._best_return_hub(
                                dx, dy, dclass, w_after, 1, tick, hubs, winds, storm_table, nfz_table, blackouts, require_power=False
                            )
                        if bat > deliv_drain + r_drain + 3.0 and not in_nfz(dx, dy, nfz_table[0]):
                            actions.append({"type": "DELIVER", "drone_id": did, "order_id": target["id"], "debug_label": "deliver"})
                            continue

                    ok_go, t_go, d_go, ex, ey, nh_go = _simulate_leg(
                        dx, dy, target["x"], target["y"], DELIV_AIM_R, dclass, pw,
                        0, tick, self.max_ticks, winds, storm_table, nfz_table, avoid_storms=True, max_steps=34,
                    )
                    deliv_t = tick + t_go
                    w_after = max(0.0, pw - float(target["weight"]))
                    rh, _, d_ret, nh_ret, _ = self._best_return_hub(
                        ex, ey, dclass, w_after, t_go + 1, tick, hubs, winds, storm_table, nfz_table, blackouts, require_power=True
                    )
                    margin = _safety_margin(dclass, d_go + d_ret) * 0.70
                    if (
                        ok_go
                        and rh is not None
                        and nh_go == 0
                        and nh_ret == 0
                        and deliv_t <= min(self.max_ticks - 1, int(target["expire_tick"]))
                        and bat >= d_go + 1.0 + d_ret + margin
                    ):
                        act = self._safe_move_action(drone, target["x"], target["y"], DELIV_AIM_R, winds, storm_table, nfz_table, f"go_{target['id']}")
                        if act["type"] == "MOVE":
                            nx, ny, s_drain, _, _ = _sim_one_move(dx, dy, act["x"], act["y"], dclass, pw, winds[0][0], winds[0][1], storm_table[0], nfz_table[0])
                            rh_n, _, r_dr_n, _, _ = self._best_return_hub(nx, ny, dclass, pw, 1, tick, hubs, winds, storm_table, nfz_table, blackouts, require_power=False)
                            if rh_n is not None and bat - s_drain >= r_dr_n + max(6.0, 0.06 * max_bat):
                                actions.append(act)
                                continue

                # Abort and RTB safely
                if docked_hub is not None:
                    if docked_hub["power_status"] != "OUTAGE" and bat < max_bat - 0.5:
                        pad_claims[docked_hub["id"]] += 1
                        actions.append({"type": "CHARGE", "drone_id": did, "hub_id": docked_hub["id"], "debug_label": "chg_cargo"})
                    else:
                        actions.append({"type": "IDLE", "drone_id": did, "debug_label": "hold_cargo"})
                else:
                    rh, _, r_dr_p, _, pref_av = self._best_return_hub(
                        dx, dy, dclass, pw, 0, tick, hubs, winds, storm_table, nfz_table, blackouts, require_power=True
                    )
                    if rh is None or r_dr_p > bat - 3.0:
                        rh, _, _, _, pref_av = self._best_return_hub(
                            dx, dy, dclass, pw, 0, tick, hubs, winds, storm_table, nfz_table, blackouts, require_power=False
                        )
                    if rh is not None:
                        actions.append(self._safe_move_action(drone, rh["x"], rh["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rtb_{rh['id']}", avoid_storms=pref_av))
                    else:
                        actions.append({"type": "IDLE", "drone_id": did, "debug_label": "rtb_hold"})
                continue

            # 2. Empty drone docked at hub
            if docked_hub is not None:
                hid = docked_hub["id"]
                powered_now = docked_hub["power_status"] != "OUTAGE"
                if (
                    docked_hub["power_status"] == "WARNING"
                    and docked_hub["blackout_in"] is not None
                    and docked_hub["blackout_in"] <= 10
                    and bat < 0.88 * max_bat
                    and pad_claims[hid] < docked_hub["charge_pads"]
                ):
                    pad_claims[hid] += 1
                    actions.append({"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "pre_bo_chg"})
                    continue

                local = [
                    o for o in available
                    if o["hub_id"] == hid
                    and o["id"] not in claimed
                    and float(o["weight"]) <= float(drone["max_payload"]) + 1e-6
                ]
                local.sort(
                    key=lambda o: (
                        -PRIORITY_RANK.get(o["priority"], 1),
                        distance(dx, dy, o["x"], o["y"]),
                        int(o["deadline_tick"]),
                        o["id"],
                    )
                )
                chosen_order = None
                for o in local[:10]:
                    ok_go, t_go, d_go, ex, ey, nh_go = _simulate_leg(
                        dx, dy, o["x"], o["y"], DELIV_AIM_R, dclass, float(o["weight"]),
                        1, tick, self.max_ticks, winds, storm_table, nfz_table, avoid_storms=True, max_steps=34,
                    )
                    if not ok_go or nh_go > 0:
                        continue
                    deliv_t = tick + 1 + t_go
                    if deliv_t > min(self.max_ticks - 1, int(o["expire_tick"])):
                        continue
                    rh, _, d_ret, nh_ret, _ = self._best_return_hub(
                        ex, ey, dclass, 0.0, t_go + 2, tick, hubs, winds, storm_table, nfz_table, blackouts, require_power=True
                    )
                    if rh is None or nh_ret > 0:
                        continue
                    req_bat = d_go + 1.0 + d_ret + _safety_margin(dclass, d_go + d_ret)
                    if bat >= req_bat:
                        chosen_order = o
                        break

                if chosen_order is not None:
                    claimed.add(chosen_order["id"])
                    actions.append({
                        "type": "LOAD",
                        "drone_id": did,
                        "hub_id": hid,
                        "order_ids": [chosen_order["id"]],
                        "debug_label": f"ld_{chosen_order['priority'][:4]}",
                    })
                    continue

                if powered_now and bat < 0.85 * max_bat:
                    pad_claims[hid] += 1
                    actions.append({"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "charge"})
                    continue

                best_hub_target = None
                best_hub_key = None
                for o in available:
                    if o["id"] in claimed or o["hub_id"] == hid:
                        continue
                    if float(o["weight"]) > float(drone["max_payload"]) + 1e-6:
                        continue
                    oh = hub_map[o["hub_id"]]
                    key = (
                        -PRIORITY_RANK.get(o["priority"], 1),
                        distance(dx, dy, oh["x"], oh["y"]) + distance(oh["x"], oh["y"], o["x"], o["y"]),
                        o["id"],
                    )
                    if best_hub_key is None or key < best_hub_key:
                        ok_r, t_r, d_r, _, _, nh_r = _simulate_leg(
                            dx, dy, oh["x"], oh["y"], HUB_AIM_R, dclass, 0.0,
                            0, tick, self.max_ticks, winds, storm_table, nfz_table, avoid_storms=True, max_steps=30,
                        )
                        if ok_r and nh_r == 0 and tick + t_r + 6 < self.max_ticks:
                            if _hub_powered_at(oh["id"], tick + t_r, blackouts) and bat >= d_r + _safety_margin(dclass, d_r):
                                best_hub_key = key
                                best_hub_target = (oh, o)

                if best_hub_target is not None:
                    oh, o = best_hub_target
                    claimed.add(o["id"])
                    actions.append(self._safe_move_action(drone, oh["x"], oh["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"repo_{oh['id']}"))
                    continue

                if powered_now and bat < max_bat - 0.5:
                    pad_claims[hid] += 1
                    actions.append({"type": "CHARGE", "drone_id": did, "hub_id": hid, "debug_label": "top_up"})
                else:
                    actions.append({"type": "IDLE", "drone_id": did, "debug_label": "dock_idle"})
                continue

            # 3. Empty drone airborne: return to best reachable powered hub
            best_ret = None
            best_any = None
            for h in hubs:
                ok_r, t_r, d_r, _, _, nh_r = _simulate_leg(
                    dx, dy, h["x"], h["y"], HUB_AIM_R, dclass, 0.0,
                    0, tick, self.max_ticks + 50, winds, storm_table, nfz_table, avoid_storms=True, max_steps=38,
                )
                av = True
                ok_d, t_d, d_d, _, _, nh_d = _simulate_leg(
                    dx, dy, h["x"], h["y"], HUB_AIM_R, dclass, 0.0,
                    0, tick, self.max_ticks + 50, winds, storm_table, nfz_table, avoid_storms=False, max_steps=38,
                )
                if ok_d and (not ok_r or (nh_d <= nh_r and d_d + 0.5 < d_r)):
                    ok_r, t_r, d_r, nh_r, av = ok_d, t_d, d_d, nh_d, False
                if not ok_r:
                    continue
                arr_t = tick + t_r
                powered_arr = _hub_powered_at(h["id"], arr_t, blackouts)
                any_key = (0 if nh_r == 0 else 1, d_r, 0 if powered_arr else 1, h["id"])
                if best_any is None or any_key < best_any[0]:
                    best_any = (any_key, h, av)
                margin = _safety_margin(dclass, d_r) * 0.55
                if bat < d_r + margin:
                    continue
                has_work = any(
                    o["hub_id"] == h["id"] and o["id"] not in claimed and float(o["weight"]) <= float(drone["max_payload"]) + 1e-6
                    for o in available
                )
                score = (
                    (0 if nh_r == 0 else 1),
                    (0 if powered_arr else 1),
                    d_r - (8.0 if (has_work and bat >= d_r + 0.55 * max_bat) else 0.0),
                    h["id"],
                )
                if best_ret is None or score < best_ret[0]:
                    best_ret = (score, h, av)

            if best_ret is not None:
                _, th, pref_av = best_ret
                actions.append(self._safe_move_action(drone, th["x"], th["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"rtb_{th['id']}", avoid_storms=pref_av))
            elif best_any is not None:
                _, th, pref_av = best_any
                actions.append(self._safe_move_action(drone, th["x"], th["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"emg_{th['id']}", avoid_storms=pref_av))
            else:
                nhub = min(hubs, key=lambda h: (distance(dx, dy, h["x"], h["y"]), h["id"]))
                actions.append(self._safe_move_action(drone, nhub["x"], nhub["y"], HUB_AIM_R, winds, storm_table, nfz_table, f"emg_{nhub['id']}", avoid_storms=True))

        return actions
