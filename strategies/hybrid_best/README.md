# Strategy: `hybrid_best` (Winner — Shipped as `TEAMCODE.py`)

## Core Idea
Combines `value_rate` scoring (exact priority weights, perishable freshness decay, on-time SLA cliff, early-turnaround bonus, and energy efficiency) with `batch_router` multi-order trips (multi-seed cheapest insertion + 2-opt + priority/deadline ordering), augmented with dynamic hub-demand & pad-congestion load-balancing (from `zone_fleet`), proactive recon zone scanning, and strict exact-physics battery safety.

## Fleet Draft
- Stateless budget-knapsack solver evaluating feasible `(HEAVY, RUNNER, SCOUT)` combinations against `fleet_budget`, `max_fleet_size`, `charge_pads`, map frontier spread (maximum distance from a 5x5 grid across `[100..900]^2` to the nearest hub), and `initial_recon_zones`.
- Leaves minimal unspent budget (`$0–$20` across public maps) while guaranteeing `>= 2 HEAVY` for `> 7.5 kg` coverage on budgets `>= 750`, strong `RUNNER` range on spread/pad-tight maps, and a `SCOUT` deployed at the hub nearest the earliest recon zone.
- Drafts `HEAVY` first, then `RUNNER`, then `SCOUT`, balanced across hubs proportionally to `charge_pads`.

## Order Choice
- Builds candidate single and multi-order batches (up to 4 stops for `HEAVY`, 3 for `RUNNER`, 2 for `SCOUT`) via multi-seed cheapest insertion, deterministic 2-opt, and priority/deadline reordering.
- Evaluates each candidate trip on exact projected delivery ticks (`<= min(239, expire_tick)`), freshness decay, on-time vs grace-window value, early-turnaround slack, `useful_work / drain` efficiency, passive recon sweep credit, return-hub continuity, and class-weight affinity.
- Tracks live per-hub demand-per-drone (`hub_demand / (hub_drone_load + 1)`) during repositioning and airborne return-to-hub selection so drones spread proportionally to demand instead of clumping at low-demand hubs.

## Charging & Blackouts
- Checks `hub_blackouts` for both current `OUTAGE` and arrival-time `OUTAGE`; never plans a return-to-charge at a hub that will be offline upon arrival.
- Pre-charges docked drones when a hub reports `WARNING` (`blackout_in <= 10`, battery `< 85%`, pad available, labeled `pre_bo_chg`).
- Tracks per-tick `pad_claims` and adds a pad-congestion penalty during airborne hub selection when battery `< 65%`.

## Hazard Handling
- Precomputes wind schedule, wind-coupled storm trajectories with wall reflection and conservative surge radii, and active NFZ windows over a 56-tick horizon once per tick.
- Fast O(1) wind-compensated clear-corridor physics with exact tick-by-tick angle-sweeping rollout whenever a leg intersects a swept storm/NFZ envelope.
- Goal-inside-storm handling disables storm-avoidance penalty for a storm containing the target hub/drop; emergency RTB always chooses the minimum-drain storm policy rather than blindly flying through storms.
- Continuous airborne single-step hard safety guard aborts to the best reachable powered hub before battery can drop below safe RTB reserve.

## Ablation Record (on `public` + `tune` only)
- **Base (`hybrid_best` v2.1):** Public Agg `575.44`, Tune Agg `469.55`
- **+ `auction` regret clearing:** Public Agg `569.36` (`-6.08`), Tune Agg `469.11` (`-0.44`) -> **Reverted**
- **+ `zone_fleet` hub-demand & pad-congestion balancing:** Public Agg `586.61` (`+11.17`), Tune Agg `479.68` (`+10.13`) -> **Kept**
- **+ `relay` Heavy trunk feeder + same-tick handoff:** Public Agg `571.50` (`-15.11`), Tune Agg `470.47` (`-9.21`) -> **Reverted**
- **+ Knapsack `min_r=2` & batching incentive tuning:** Public Agg `589.39` (`+2.78`), Tune Agg `483.66` (`+3.98`) -> **Kept**

## Strengths
- **Rank #1 across every suite** (`Public`, `Tune`, `Holdout`, and `All-16`).
- **0 crashes, 0 NFZ violations, 0 invalid actions** across all 16 benchmark maps.
- Scans **100% of recon zones** across all public, tune, and holdout maps (typically within 3–6 ticks of activation).
- Fast (`1.74 s` avg CPU/map, `<= 58 ms` max single-tick wall time on public maps).

## Weaknesses
- Average batch size remains conservative (~1.1–1.2 stops) due to strict battery/freshness margins, capping `energy_efficiency` around `89–98 / 175`.
- Still uses greedy per-drone trip construction rather than multi-tick lookahead over upcoming order spawns or coordinated multi-drone pickup handoffs.

## Benchmark Results
- **Public Agg (0.7*Avg + 0.3*Min):** `589.39` (Avg `616.7`, Min `525.7`) — Maps 1-4: `665.50`, `606.93`, `668.54`, `525.73`
- **Tune Agg:** `483.66` (Avg `506.3`, Min `430.8`)
- **Holdout Agg:** `456.33` (Avg `471.5`, Min `420.9`)
- **All-16 Agg:** `490.87`
- **Totals across all 16 maps:** `0` crashes, `0` NFZ hits, `0` invalid actions, avg CPU `1742.2 ms`.
