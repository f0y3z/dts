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
- **0 crashes, 0 NFZ hits, 0 invalid actions** across all 16 maps, fast (~1.38 s avg CPU/map).
- Big improvement over single-order strategies on frontier, storm-heavy, and holdout maps (`Holdout Agg = 432.27` vs `413.82` for `value_rate`, `pub_04_frontier_relay = 507.05` vs `467.84`).

## Weaknesses
- Heavy-biased fleet leaves $50-$60 unspent on several budgets and fields fewer concurrent drones (e.g., 8 drones on $1000 vs 10 possible).
- Conservative safety margin (`~35-40` battery on Heavy/Runner) restricted average batch size to ~1.1 stops.
- No dedicated recon zone scanning.

## Benchmark Results
- **Public Agg (0.7*Avg + 0.3*Min):** `549.01` (Avg `567.0`, Min `507.1`) — Maps 1-4: `584.58`, `564.80`, `611.57`, `507.05`
- **Tune Agg:** `438.88` (Avg `474.9`, Min `354.8`)
- **Holdout Agg:** `432.27` (Avg `457.0`, Min `374.6`)
- **Totals across all 16 maps:** `0` crashes, `0` NFZ hits, `0` invalid actions, avg CPU `1384.8 ms`.
