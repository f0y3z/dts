# Strategy: `hybrid_best` (Winner -> Shipped as `TEAMCODE.py`)

## Core Idea
Unifies expected value-rate scoring (`value_rate`) with multi-order tour construction (`batch_router`) on an exact-physics battery, hazard, and deadline safety layer, enhanced via controlled one-at-a-time ablations with **pre-charge lookahead** and **`zone_fleet`-style 10-tick dynamic sector rebalancing (`ONLINE`-only return affinity)**. Candidate single- and multi-order trips are scored by expected points per cycle tick — explicitly modeling priority multipliers (`4x/2x/1x`), perishable freshness decay, the on-time SLA cliff (`700` vs `225`), early-turnaround bonus (`+60`), `useful_work / battery` energy efficiency, passive recon piggyback, and return-hub continuity.

## Fleet Draft
- Stateless budget-knapsack enumeration over all feasible `(HEAVY, RUNNER, SCOUT)` combinations respecting `fleet_budget` and `max_fleet_size`.
- Computes geometric frontier spread (`_map_frontier_score` across a 5×5 map grid) and pad tightness (`total_pads`) to shift class weights automatically between balanced/Scout-rich valley maps (`S3/R4/H2`, `S5/R3/H2`) and longer-range Runner/Heavy frontier maps (`S3/R5/H2`, `S2/R4/H2`).
- Drafts `HEAVY` first, then `RUNNER`, then `SCOUT`, assigning home hubs proportionally to `charge_pads` while placing at least one `SCOUT` near the earliest initial recon zone.

## Order Choice
- Processes docked empty drones after pre-blackout pad reservation, prioritizing Heavies when local `>7.5 kg` cargo is waiting and ascending `max_payload` (`SCOUT -> RUNNER -> HEAVY`) otherwise so Scouts take light perishables while Heavies take heavy batches.
- Evaluates up to 5 top local seeds per drone and expands each to up to `4` stops (`HEAVY`), `3` (`RUNNER`), or `2` (`SCOUT`) via cheapest insertion + 2-opt + priority/deadline ordering variants, accepting stops whose marginal value exceeds the trip's cycle opportunity cost (`0.25 * median_rate`).
- **Pre-charge lookahead:** When pads are free and waiting `1–5` ticks (`1–4` for batches) unlocks a feasible trip whose rate (including charge-wait ticks in the denominator) beats the best immediately feasible trip by `> 1.18x`, the drone charges instead of settling for an inferior single order.
- **Recon scanning:** Piggybacks passive `sensor_radius` sweeps during delivery/return legs and dispatches the nearest fast idle `SCOUT`/`RUNNER` to active recon zones with unrevealed orders.
- **Repositioning & Sector Rebalancing:** Balances cross-hub repositioning by demand per assigned drone (`crowd_div`) and rebalances soft hub sectors every 10 ticks (discounting `WARNING`/`OUTAGE` hubs) to guide airborne return-to-base decisions when hubs are `ONLINE`.

## Charging & Blackouts
- Tracks deterministic per-tick `pad_claims` against each hub's `charge_pads`.
- Pre-charges at hubs showing `WARNING` (`blackout_in <= 10`, battery `< 85%`) when pads are free.
- Enforces arrival-time blackout checks (`_hub_powered_at`) on all planned trips and prefers `ONLINE` hubs on return; in emergency/abort RTB, checks actual battery reachability (`r_dr_p <= bat - 3.0`) and safely lands at an `OUTAGE` hub (where docked `IDLE` costs `0.0` battery/tick) rather than attempting an unreachable powered hub.

## Hazard Handling
- Precomputes exact wind-forecast schedules, wind-coupled storm trajectories (`v + 0.15 * wind`, wall reflections, conservative `max(radius, target_radius)` during `WARNING`/`SURGE`), and active NFZ windows over a 56-tick horizon once per tick.
- Uses O(1) crosswind-cancelled physics on clear corridors (checked against swept storm + NFZ envelopes) and exact tick-by-tick angle-sweep steering near hazards; disables storm-avoidance penalty when a target hub lies inside a storm so drones never stall outside storm-covered hubs.
- Enforces an airborne post-step survival guard before every delivery step so changing winds/storms trigger timely RTB before battery reaches a point of no return.

## Ablation Decisions (Tuned Strictly on `tune` + `public`; `holdout` Untouched)
- **Kept — Pre-charge lookahead + cargo-abort reachability guard:** Public Agg `589.39 -> 602.20` (`+12.81`), Tune Agg `483.66 -> 497.43` (`+13.77`).
- **Kept — `zone_fleet` 10-tick dynamic sector rebalancing (`ONLINE`-only return affinity):** Public Agg `602.20 -> 612.54` (`+10.34`), Tune Agg `497.43 -> 500.45` (`+3.02`), and generalized cleanly on untouched Holdout (`456.33 -> 459.18`, Avg `471.53 -> 476.34`).
- **Rejected — `auction` regret clearing:** Regressed both Public (`-14.25`) and Tune (`-0.82`, 1 crash) by disrupting class-specialized `HEAVY >7.5 kg` / `SCOUT -> RUNNER` ordering.
- **Rejected — `relay` Heavy-to-courier trunk handoff:** Regressed Public (`-22.28`) and Tune (`-4.56`) when triggered; direct multi-stop Heavy batches beat 2-hop relay on turnaround and energy efficiency.

## Strengths
- **Rank #1 across all suites** (`Public`, `Tune`, `Holdout`, and `All-16`), with **`0` crashes, `0` NFZ hits, and `0` invalid actions across all 16 benchmark maps** (`125.0/125` Fleet Safety on every map).
- Captures `100%` of active recon zones (`1/1` on every map with recon) and finishes well inside CPU limits (`2.35 s` avg CPU/map vs `30 s` limit).

## Weaknesses
- Conservative safety reserve (`max(8, 0.08*max_bat + 0.10*drain) + 5.5` near storms) leaves some late-game margin unused on sparse deep-frontier maps (`pub_04_frontier_relay: 549.99`, `hold_05_mega_hub_spoke: 419.14`).
- Swept storm envelope (`rf + 42u`) occasionally triggers full tick-by-tick rollouts when a storm passes near a corridor (`tune_05_storm_gauntlet` CPU `5.86 s`, still `< 20%` of the `30 s` budget).

## Benchmark Results (Final 16-Map Run)
- **Public Agg (`0.7*Avg + 0.3*Min`):** **`612.54`** (Avg `639.35`, Min `549.99`)
  - `pub_01_valley_ops`: `693.27` (`102/145` delivered, `91` on-time)
  - `pub_02_gale_corridor`: `632.88` (`101/155` delivered, `87` on-time)
  - `pub_03_cold_chain_surge`: `681.26` (`113/160` delivered, `99` on-time)
  - `pub_04_frontier_relay`: `549.99` (`72/145` delivered, `66` on-time)
- **Tune Agg:** **`500.45`** (Avg `526.77`, Min `439.05`)
- **Holdout Agg (Primary Ranking Metric):** **`459.18`** (Avg `476.34`, Min `419.14`)
- **All-16 Agg:** **`500.94`** (Avg `536.00`, Min `419.14`)
- **Totals across all 16 maps:** `0` crashes, `0` NFZ hits, `0` invalid actions, avg CPU `2354.5 ms`.
