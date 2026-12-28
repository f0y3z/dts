# Strategy: `auction`

## Core Idea
Every idle docked drone independently evaluates candidate single-order trips, 2-order batches, and recon sweeps, submitting value-rate bids to a global auction. Assignments clear iteratively by a regret-weighted marginal surplus score (`0.55 * top_bid + 0.45 * (top_bid - second_disjoint_bid)`).

## Fleet Draft
- Stateless knapsack draft adapting to frontier spread, pad count, and recon zones; places a `SCOUT` near the earliest recon zone and distributes drones proportionally to `charge_pads`.

## Order Choice
- Generates local single-order bids, 2-order paired batch bids (with a `+6%` efficiency synergy bonus), and virtual recon-sweep bids per drone.
- Clears the global auction deterministically, locking winning order IDs and invalidating conflicting bids at each round.

## Charging & Blackouts
- Pre-charges before `WARNING` blackouts (`blackout_in <= 10`, battery `< 85%`) and respects `charge_pads`.
- Avoids returning to hubs that will be in `OUTAGE` on arrival.

## Hazard Handling
- Precomputed wind, storm trajectory, and NFZ schedules with O(1) clear-corridor physics + exact steering rollouts near hazards and single-step airborne safety guard.

## Strengths
- **0 crashes, 0 NFZ hits, 0 invalid actions** across all 16 benchmark maps.
- Very strong on `pub_01_valley_ops` (`650.46`) and solid across `tune` (`450.83`, #2 among the 7 base paradigms).

## Weaknesses
- Evaluating multiple candidate bids per drone increases CPU (`2426.8 ms` avg).
- Limited to 2-order batches and lacks dynamic hub-demand load balancing on return legs.

## Benchmark Results
- **Public Agg (0.7*Avg + 0.3*Min):** `546.77` (Avg `568.5`, Min `496.1`) — Maps 1-4: `650.46`, `524.21`, `603.27`, `496.06`
- **Tune Agg:** `450.83` (Avg `471.0`, Min `403.8`)
- **Holdout Agg:** `430.32` (Avg `448.4`, Min `388.1`)
- **All-16 Agg:** `457.26`
- **Totals across all 16 maps:** `0` crashes, `0` NFZ hits, `0` invalid actions, avg CPU `2426.8 ms`.
