# Strategy: `relay`

## Core Idea
Hub-to-hub trunk-and-spoke relay: drafts **`HEAVY` drones FIRST in fleet execution order** (`D01_H`, `D02_H`, ...) followed by `RUNNER` and `SCOUT` couriers so a Heavy can `UNLOAD` a bulk cargo batch at a forward hub `B` and a faster courier docked at `B` can `LOAD` those exact orders on the **same tick (0-tick handoff)**. Automatically compares hub-to-hub Heavy trunk batches (`2–5` orders up to `16 kg` whose drop points lie much closer to hub `B`) against direct delivery, falling back smoothly to direct batched delivery whenever direct beats relay.

## Fleet Draft
- Stateless budget-knapsack draft favoring `HEAVY` (`2–3`) and `RUNNER` (`2–6`) plus `SCOUT` (`1–4`), **strictly ordered `["HEAVY"] * nh + ["RUNNER"] * nr + ["SCOUT"] * ns`** to satisfy the engine's sequential action-execution invariant for same-tick `UNLOAD -> LOAD`.
- Home hubs allocated proportionally to `charge_pads`, with a `SCOUT` placed near the earliest recon zone.

## Order Choice
- Tracks `same_tick_relayed[hub_id]` and `unloaded_by_idx[order_id]` during `decide()`; Phase 1 executes Heavy `UNLOAD` actions first, exposing unloaded orders immediately to strictly later-indexed (`unloaded_by_idx < my_idx`) couriers in Phase 3.
- `_find_best_relay_batch()` identifies local `<= 7.5 kg` orders with `d_bo < 0.78 * d_ao`, `d_ab + d_bo <= 1.32 * d_ao`, and `d_ao >= 300u`, packs up to `5` orders / `16 kg`, validates exact Heavy flight + post-unload safety, and credits `75%` of downstream delivery value per cycle tick against the best direct single/pair trip.
- Idle couriers prioritize repositioning toward hubs with incoming Heavy relay deliveries (`incoming_relay_hubs`).

## Charging & Blackouts
- Pre-charges at `WARNING` hubs (`blackout_in <= 10`, battery `< 85%`) up to `charge_pads`.
- Allows Heavy relay legs into a hub even if it enters blackout only if the Heavy retains enough battery to safely reach a powered fallback hub after unloading.
- Emergency RTB checks battery reachability (`r_dr_p <= bat - 3.0`) so low-battery drones park safely at a closer unpowered hub (`0` drain when docked `IDLE`) instead of attempting an unreachable powered hub.

## Hazard Handling
- Precomputes wind-coupled storm trajectories, conservative surge radii, and NFZ schedules over a 56-tick horizon.
- O(1) clear-corridor physics + exact tick-by-tick storm/NFZ angle-sweep steering + airborne post-step survival guard.

## Strengths
- **0 crashes, 0 NFZ hits, 0 invalid actions** across all 16 benchmark maps.
- **Rank #2 on Tune (`454.97`) and All-16 (`460.62`), and Rank #3 on Holdout (`433.29`)**, demonstrating strong resilience across dense surge and blackout maps (`tune_04: 408.11`, `tune_05: 538.22`, `hold_02: 489.56`).

## Weaknesses
- In this engine's scoring model, `useful_work` always measures immutable `origin_hub -> drop` distance (relaying does not earn extra work credit), while 2-hop relay pays extra load/unload ticks, perishable freshness decay during slow Heavy transit, and occasional deadhead flights when a forward hub lacks an immediate courier (`pub_04_frontier_relay: 455.40` vs `549.99` for `hybrid_best`).
- When tested inside `hybrid_best`, direct multi-stop Heavy batching consistently outperformed 2-hop relay.

## Benchmark Results (Final 16-Map Run)
- **Public Agg (`0.7*Avg + 0.3*Min`):** `533.70` (Avg `567.26`, Min `455.40`) — Maps 1–4: `619.25`, `574.18`, `620.21`, `455.40`
- **Tune Agg:** `454.97` (Avg `475.06`, Min `408.11`)
- **Holdout Agg:** `433.29` (Avg `449.46`, Min `395.55`)
- **All-16 Agg:** `460.62` (Avg `488.51`, Min `395.55`)
- **Totals across all 16 maps:** `0` crashes, `0` NFZ hits, `0` invalid actions, avg CPU `3132.8 ms`.
