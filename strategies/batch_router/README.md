# Strategy: `batch_router`

## Core Idea
Builds multi-order delivery routes using multi-seed greedy cheapest insertion combined with deterministic 2-opt tour refinement (and deadline-ordered variants), validating every multi-stop route with exact-physics battery, payload, expiry/tick-239, and powered-hub return checks.

## Fleet Draft
- Stateless budget-aware batch fleet emphasizing `HEAVY` (`16 kg`) and `RUNNER` (`7.5 kg`) payload capacity alongside `SCOUT` support, distributed proportionally to hub `charge_pads`.

## Order Choice
- Evaluates up to 6 high-value local seed orders per docked drone.
- Expands each seed up to 5 stops (`HEAVY`), 4 (`RUNNER`), or 2 (`SCOUT`) via cheapest insertion + 2-opt, accepting insertions whose marginal value exceeds the round-trip opportunity cost per tick.
- Persists each airborne drone's optimized delivery sequence in `self.planned_order_seq`, delivering any stop within `DELIVERY_RADIUS` and falling back to safe single-stop or RTB if conditions tighten.

## Charging & Blackouts
- Charges early when below `52%` at a powered hub with open pads so drones depart with enough energy for multi-stop loops; pre-charges before `WARNING` blackouts.
- Never routes returns to hubs that will be in `OUTAGE` on arrival.

## Hazard Handling
- Precomputes wind-coupled storm trajectories, surge radii, and NFZ activation windows across a 56-tick horizon.
- O(1) clear-corridor physics + exact tick-by-tick storm/NFZ steering rollouts near hazards.

## Strengths
- **0 crashes, 0 NFZ hits, 0 invalid actions** across all 16 benchmark maps, and the **fastest custom strategy** (`1953.1 ms` avg CPU/map).
- Big improvement over single-order strategies on frontier, storm-heavy, and holdout maps (`Holdout Agg = 432.09` vs `413.82` for `value_rate`, `pub_04_frontier_relay = 507.05` vs `467.84`).

## Weaknesses
- Heavy-biased fleet leaves `$50–$60` unspent on several budgets and fields fewer concurrent drones (e.g., 8 drones on `$1000` vs 9–10 possible).
- Conservative safety margin and lack of pre-charge lookahead restrict average batch size.
- No dedicated recon zone scanning (`0/1` recon on `pub_03_cold_chain_surge`).

## Benchmark Results (Final 16-Map Run)
- **Public Agg (`0.7*Avg + 0.3*Min`):** `546.97` (Avg `564.08`, Min `507.05`) — Maps 1–4: `578.12`, `566.03`, `605.11`, `507.05`
- **Tune Agg:** `440.29` (Avg `475.22`, Min `358.78`)
- **Holdout Agg:** `432.09` (Avg `456.75`, Min `374.55`)
- **All-16 Agg:** `450.99` (Avg `490.51`, Min `358.78`)
- **Totals across all 16 maps:** `0` crashes, `0` NFZ hits, `0` invalid actions, avg CPU `1953.1 ms`.
