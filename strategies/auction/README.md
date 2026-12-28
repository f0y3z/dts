# Strategy: `auction`

## Core Idea
Global iterative regret auction: every ready docked drone evaluates candidate single orders, nearby 2-order batches, and recon sweeps as marginal value-per-cycle-tick bids, and a central clearing loop allocates tasks iteratively by blending absolute bid value with **regret** (`0.55 * top_bid + 0.45 * (top_bid - second_disjoint_bid)`), ensuring scarce drones (e.g., a Heavy uniquely able to lift a `>7.5 kg` order or a Scout uniquely fast to reach a recon zone) win their highest-leverage tasks first.

## Fleet Draft
- Stateless budget-knapsack draft selecting `(HEAVY, RUNNER, SCOUT)` combinations based on `fleet_budget`, `max_fleet_size`, and geometric frontier spread (`_map_frontier_score`), distributing drones across hubs proportionally to `charge_pads`.

## Order Choice
- Each docked empty drone generates up to 10 single-order bids, nearby 2-order pair bids (`1.06x` batch synergy bonus), and active recon sweep bids (`RZ:<id>`).
- The iterative clearing loop repeatedly selects the drone with highest `0.55 * top + 0.45 * regret`, claims its winning items, strips conflicting bids from remaining drones, and repeats until no valid bids remain.
- Unassigned docked drones charge or reposition toward hubs with the highest unclaimed order value per travel tick.

## Charging & Blackouts
- Pre-charges docked drones at `WARNING` hubs (`blackout_in <= 10`, battery `< 85%`) while respecting `charge_pads`.
- Verifies arrival-time power status (`_hub_powered_at`) on trip returns and repositioning; falls back to the nearest reachable hub on emergency RTB.

## Hazard Handling
- Precomputes wind-coupled storm trajectories, conservative surge radii, and active NFZ windows over a 56-tick horizon.
- Uses O(1) wind-compensated clear-corridor estimation combined with tick-by-tick steering rollouts and angle sweeps around hazards, plus an airborne post-step survival guard.

## Strengths
- **0 crashes, 0 NFZ hits, 0 invalid actions** across all 16 benchmark maps.
- Strong valley performance (`pub_01_valley_ops: 650.46`, 2nd best on `pub_01`) and solid Tune Agg (`450.83`, 3rd overall on Tune) thanks to global conflict resolution when multiple drones dock simultaneously.

## Weaknesses
- Limited to 2-order pairs (no 3–4 stop 2-opt batches) and lacks pre-charge lookahead, capping throughput and energy efficiency relative to `hybrid_best`.
- Computing full candidate bid lists for every docked drone each tick makes it slower (`3370.1 ms` avg CPU/map) and under-scans recon when a recon bid loses to a local CRITICAL order (`0/1` recon on `pub_02` and `pub_03`).

## Benchmark Results (Final 16-Map Run)
- **Public Agg (`0.7*Avg + 0.3*Min`):** `546.77` (Avg `568.50`, Min `496.06`) — Maps 1–4: `650.46`, `524.21`, `603.27`, `496.06`
- **Tune Agg:** `450.83` (Avg `471.00`, Min `403.77`)
- **Holdout Agg:** `430.32` (Avg `448.44`, Min `388.05`)
- **All-16 Agg:** `457.26` (Avg `486.91`, Min `388.05`)
- **Totals across all 16 maps:** `0` crashes, `0` NFZ hits, `0` invalid actions, avg CPU `3370.1 ms`.
