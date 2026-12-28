# Strategy: `zone_fleet`

## Core Idea
Partitions the fleet across hub sectors at tick 0 and dynamically rebalances drone-to-hub assignments every 10 ticks based on live weighted order demand, pad availability, and hub blackouts.

## Fleet Draft
- Stateless knapsack draft balancing `HEAVY`, `RUNNER`, and `SCOUT` across hubs proportionally to `charge_pads`; each drone's initial sector is its spawn hub.

## Order Choice
- Boosts orders whose drop points fall inside the drone's assigned hub sector (`+12%`) and gives return-to-sector affinity when returning from deliveries.
- Rebalances up to 2 empty drones every 10 ticks whenever an under-served hub's demand-per-drone exceeds another hub's by `> 1.65x`, down-weighting hubs in `OUTAGE` or imminent `WARNING`.
- Supports single and 2-order batched trips plus sector-priority recon sweeps.

## Charging & Blackouts
- Pre-charges before `WARNING` blackouts, respects pad limits, and shifts sector demand away from blacked-out hubs during rebalancing.

## Hazard Handling
- Precomputed wind/storm/NFZ tables, O(1) clear-corridor physics + exact steering rollouts, and continuous airborne safety guard.

## Strengths
- Strongest non-hybrid strategy on `Public Agg` (`559.21`), excelling on asymmetric frontier maps (`pub_04_frontier_relay = 523.26`, `tune_06_relay_surge = 455.39`, `hold_04_deep_frontier = 438.78`) by preventing drones from clumping at one hub.
- Its core demand-balancing idea directly boosted `hybrid_best` by `+11.2` pts on Public and `+10.1` pts on Tune when ablated in.

## Weaknesses
- Rigid sector migration can cause extra empty repositioning flights on symmetric maps (`pub_02` = `535.25`).
- 1 crash on `tune_02_heavy_gale` across all 16 maps (`0` NFZ, `0` invalid).

## Benchmark Results
- **Public Agg (0.7*Avg + 0.3*Min):** `559.21` (Avg `574.6`, Min `523.3`) — Maps 1-4: `639.75`, `535.25`, `600.23`, `523.26`
- **Tune Agg:** `442.19` (Avg `469.2`, Min `379.2`)
- **Holdout Agg:** `429.62` (Avg `446.3`, Min `390.7`)
- **All-16 Agg:** `454.64`
- **Totals across all 16 maps:** `1` crash, `0` NFZ hits, `0` invalid actions, avg CPU `2926.8 ms`.
