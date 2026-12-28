# Strategy: `relay`

## Core Idea
Uses `HEAVY` drones as hub-to-hub trunk cargo feeders hauling multi-order batches (`<= 16 kg`) from origin hub A to a forward intermediate hub B, where faster `RUNNER` and `SCOUT` drones finish delivery. Drafts `HEAVY` drones strictly first (`D01_H`, `D02_H`, ...) so `UNLOAD` followed by `LOAD` from a later-ID drone succeeds on the exact same tick (0-tick handoff, 0 invalid actions).

## Fleet Draft
- Stateless knapsack draft listing all `HEAVY` drones first, then `RUNNER`, then `SCOUT`, guaranteeing the engine execution-order invariant required for zero-tick same-tick handoffs.

## Order Choice
- Automatically identifies relay-worthy `<= 7.5 kg` orders where `dist(B, drop) < 0.78 * dist(A, drop)` and `dist(A, B) + dist(B, drop) <= 1.32 * dist(A, drop)` with sufficient deadline slack for both legs.
- Packs 2–5 relay orders onto a `HEAVY` when trunk-haul rate exceeds direct delivery rate; otherwise runs standard direct single/2-order trips.
- Injects same-tick `UNLOAD`ed orders directly into the local candidate pool of strictly later-index drones docked at hub B.

## Charging & Blackouts
- Validates that relay destination hub B will be powered on arrival (or that the `HEAVY` retains enough battery to reach another powered hub after unloading).
- Pre-charges before `WARNING` blackouts and respects charging pad limits.

## Hazard Handling
- Precomputed wind/storm/NFZ tables with exact steering rollouts and continuous airborne safety checks.

## Strengths
- Cleanly executes zero-tick `UNLOAD -> LOAD` handoffs with **0 invalid actions** and **0 NFZ hits** across all 16 maps.
- Competitive on held-out frontier/hub-and-spoke maps (`Holdout Agg = 433.29`, #3 overall).

## Weaknesses
- Slow `HEAVY` trunk speed (`22 u/t`) delays delivery ticks compared to direct `RUNNER`/`SCOUT` trips that land at the forward hub afterward, hurting `ontime_sla`, perishable freshness (which never resets on `UNLOAD`), and `early_bonus`.
- 2 crashes across 16 maps when long relay legs overlapped sudden storm/blackout shifts.

## Benchmark Results
- **Public Agg (0.7*Avg + 0.3*Min):** `525.02` (Avg `562.7`, Min `437.1`) — Maps 1-4: `619.25`, `574.18`, `620.21`, `437.12`
- **Tune Agg:** `437.88` (Avg `466.6`, Min `370.9`)
- **Holdout Agg:** `433.29` (Avg `449.5`, Min `395.6`)
- **All-16 Agg:** `450.21`
- **Totals across all 16 maps:** `2` crashes, `0` NFZ hits, `0` invalid actions, avg CPU `2252.9 ms`.
