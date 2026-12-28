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
- **0 crashes, 0 NFZ hits, and 0 invalid actions across all 16 benchmark maps** (achieving a full `125.0/125` Fleet Safety on every map after adding exact battery-reachability fallback during RTB).
- Huge jump over baseline (`+388.14` pts on Public Agg, `+317.84` pts on Holdout Agg).

## Weaknesses
- Single-order trips only: wastes battery and drone-ticks on separate round trips (`energy_efficiency` ~76–98).
- Ignores value-per-tick rate, perishable freshness decay, early-turnaround bonus, and recon zone scanning.
- Runs full tick-by-tick leg rollouts even on clear corridors (`3842.8 ms` avg CPU/map).

## Benchmark Results (Final 16-Map Run)
- **Public Agg (`0.7*Avg + 0.3*Min`):** `539.65` (Avg `566.48`, Min `477.05`) — Maps 1–4: `633.26`, `543.61`, `611.98`, `477.05`
- **Tune Agg:** `438.08` (Avg `464.53`, Min `376.38`)
- **Holdout Agg:** `419.73` (Avg `445.23`, Min `360.23`)
- **All-16 Agg:** `446.01` (Avg `482.78`, Min `360.23`)
- **Totals across all 16 maps:** `0` crashes, `0` NFZ hits, `0` invalid actions, avg CPU `3842.8 ms`.
