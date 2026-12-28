# Strategy: `zone_fleet`

## Core Idea
Partitions the fleet across hub sectors proportionally to charging pads at tick 0 and **dynamically rebalances sector assignments every 10 ticks** based on live priority-weighted hub demand, pad counts, and blackout status. Drones prefer orders whose drop points fall in their assigned sector (`1.12x` affinity) and favor returning to their sector hub (`-5.0` battery-equivalent affinity), minimizing cross-map deadheading and hub crowding.

## Fleet Draft
- Stateless budget-knapsack fleet draft adapting to `fleet_budget`, `max_fleet_size`, and frontier geometry, assigning home hubs proportionally to `charge_pads` and placing at least one `SCOUT` near the earliest initial recon zone.

## Order Choice
- Rebalances up to 2 idle/empty drones per 10-tick wave whenever another hub's demand-per-drone ratio exceeds the current sector's by `> 1.65x`, while discounting `OUTAGE` (`0.25x`) and `WARNING` (`0.55x`) hubs.
- Docked drones select their best feasible single order or 2-order pair at their current hub (`1.05x` pair bonus), with sector-drop affinity and exact-physics battery/expiry validation.
- Idle docked drones outside their newly assigned sector safely migrate to their sector hub.
- Active recon zones are swept by the nearest eligible `SCOUT`/`RUNNER` (preferring the drone assigned to the recon zone's sector).

## Charging & Blackouts
- Pre-charges at `WARNING` hubs (`blackout_in <= 10`, battery `< 85%`) up to `charge_pads`.
- Validates arrival-time hub power (`_hub_powered_at`) on planned trips; emergency RTB checks reachability (`r_dr_p <= bat - 3.0`) before preferring a distant powered hub over a closer unpowered hub.

## Hazard Handling
- Precomputes wind-coupled storm trajectories, conservative surge radii, and NFZ schedules over a 56-tick horizon.
- O(1) clear-corridor physics + exact tick-by-tick storm/NFZ angle-sweep steering + airborne post-step survival guard.

## Strengths
- **Rank #2 overall on both Holdout (`434.39`) and Public (`559.21`)** — strongest non-hybrid specialist on frontier maps (`pub_04_frontier_relay: 523.26`, `hold_04_deep_frontier: 438.78`) and storm/pad-crisis maps (`tune_05: 555.22`, `hold_06: 492.91`).
- Its 10-tick dynamic sector rebalancing idea directly improved `hybrid_best` when ablated in (`+10.34` Public Agg, `+3.02` Tune Agg).

## Weaknesses
- Limited to 2-order pairs and lacks pre-charge lookahead, trailing `hybrid_best` by `24.79` pts on Holdout and `53.33` pts on Public.
- Suffered `1` crash across the 16 maps (`tune_02_heavy_gale`) when sector return preference biased a low-battery return path under heavy gale winds (`100.0` vs `125.0` safety on that map).

## Benchmark Results (Final 16-Map Run)
- **Public Agg (`0.7*Avg + 0.3*Min`):** `559.21` (Avg `574.62`, Min `523.26`) — Maps 1–4: `639.75`, `535.25`, `600.23`, `523.26`
- **Tune Agg:** `445.55` (Avg `473.97`, Min `379.21`)
- **Holdout Agg:** `434.39` (Avg `453.13`, Min `390.66`)
- **All-16 Agg:** `457.69` (Avg `491.32`, Min `379.21`)
- **Totals across all 16 maps:** `1` crash (`tune_02_heavy_gale`), `0` NFZ hits, `0` invalid actions, avg CPU `2946.3 ms`.
