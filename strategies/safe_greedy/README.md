# Strategy: `safe_greedy`

## Core Idea
Upgrade the naive starter baseline with exact-physics trajectory validation, wind-compensated edge targeting, and strict battery/hazard/deadline safety while keeping simple greedy single-order selection (highest priority, then nearest drop).

## Fleet Draft
- Stateless budget-aware balanced mix (`RUNNER`, `SCOUT`, `HEAVY` pattern) filling up to `max_fleet_size` and `fleet_budget`.
- Home hubs assigned proportionally to each hub's `charge_pads` count, tie-broken deterministically by hub ID.

## Order Choice
- At a hub, inspects feasible local `AVAILABLE` orders sorted by `(priority, distance, deadline_tick, id)`.
- Simulates exact delivery + return-to-powered-hub leg before loading; rejects any order that cannot be delivered by `min(239, expire_tick)` or that violates the battery safety margin.
- If idle at a hub with `>= 85%` battery and no local work, repositions safely to another powered hub with waiting orders.

## Charging & Blackouts
- Checks `hub_blackouts` for both current `OUTAGE` and arrival-time `OUTAGE` before planning any return/reposition.
- Pre-charges at hubs showing `WARNING` (`blackout_in <= 10`, battery `< 88%`) when pads are free.
- Tracks per-tick `pad_claims` deterministically.

## Hazard Handling
- Precomputes wind-coupled storm positions and conservative surge radii across a 48-tick horizon once per tick.
- Wind-compensated steering aims for the edge of `DELIVERY_RADIUS` (`18.5u`) and `HUB_DOCK_RADIUS` (`23.5u`).
- Sweeps steering angles to strictly avoid active NFZs (`pad = 2.0-3.0u`) and avoidable storms; disables storm-avoidance penalty when a hub or drop lies inside a storm so drones never stall outside a storm-covered hub.

## Strengths
- Eliminates almost all crashes (0 crashes on all 4 public and 6 tune maps) and achieves 0 NFZ violations and 0 invalid actions across all 16 benchmark maps.
- Huge jump over baseline (+387.7 pts on Public Agg, +303.4 pts on Holdout Agg).

## Weaknesses
- Single-order trips only: wastes battery and drone-ticks on separate round trips (`energy_efficiency` ~88-96 vs potential 130+).
- Ignores value-per-tick rate, perishable freshness decay, early-turnaround bonus, and recon zone scanning.
- Runs full tick-by-tick leg rollouts even on clear corridors (~3.8s CPU/map).

## Benchmark Results
- **Public Agg (0.7*Avg + 0.3*Min):** `539.22` (Avg `566.2`, Min `476.1`) — Maps 1-4: `633.26`, `543.61`, `611.98`, `476.15`
- **Tune Agg:** `439.99` (Avg `464.8`, Min `382.2`)
- **Holdout Agg:** `405.31` (Avg `439.9`, Min `324.6`)
- **Totals across all 16 maps:** `1` crash (`hold_04_deep_frontier`), `0` NFZ hits, `0` invalid actions, avg CPU `3796.9 ms`.
