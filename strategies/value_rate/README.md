# Strategy: `value_rate`

## Core Idea
Single-order dispatch maximizing expected scoring points per cycle tick and per unit of battery used, explicitly modeling priority multipliers (`4x/2x/1x`), perishable freshness decay, the on-time SLA cliff (`700` on-time vs `225` late), early-turnaround bonus (`+60`), and `useful_work / battery` efficiency.

## Fleet Draft
- Stateless budget-aware fleet favoring high speed-per-credit (`SCOUT` + `RUNNER`) with `2 HEAVY` drones for `>7.5 kg` coverage; adapts slightly toward `RUNNER` when average inter-hub distance exceeds `520u`.
- Home hubs allocated proportionally to `charge_pads`.

## Order Choice
- Processes empty drones in ascending `max_payload` order (`SCOUT -> RUNNER -> HEAVY`) so fast Scouts claim light orders while Heavies specialize in `>7.5 kg` cargo.
- Scores each local candidate by `(exact_order_pts + 140 * useful_work/drain) / (cycle_ticks + 0.55 * recharge_ticks)` with urgency and class-weight affinity multipliers.
- Repositioning targets hubs maximizing expected value-rate discounted by travel ticks.

## Charging & Blackouts
- Pre-charges at `WARNING` hubs (`blackout_in <= 10`, battery `< 85%`) while respecting `charge_pads`.
- Avoids returning to hubs that will be in `OUTAGE` at arrival time.

## Hazard Handling
- Precomputes wind-coupled storm trajectories and active NFZ schedules once per tick.
- Uses O(1) wind-compensated clear-corridor physics when the straight corridor is clear of swept storm/NFZ envelopes, falling back to exact tick-by-tick steering rollouts near hazards.
- Crosswind-cancelled aiming + angle sweeps guarantee 0 NFZ violations and 0 crashes.

## Strengths
- **0 crashes, 0 NFZ hits, 0 invalid actions** across all 16 benchmark maps.
- Fast (~2.17 s avg CPU per map, well within the 30 s budget) and stronger than `safe_greedy` on both Tune (`443.31` vs `439.99`) and Holdout (`413.82` vs `405.31`).

## Weaknesses
- Single-order trips only, capping `energy_efficiency` around `87-96` and throughput on dense/heavy maps.
- No proactive recon zone scanning.

## Benchmark Results
- **Public Agg (0.7*Avg + 0.3*Min):** `536.42` (Avg `565.8`, Min `467.8`) — Maps 1-4: `627.70`, `563.21`, `604.51`, `467.84`
- **Tune Agg:** `443.31` (Avg `475.3`, Min `368.7`)
- **Holdout Agg:** `413.82` (Avg `434.1`, Min `366.5`)
- **Totals across all 16 maps:** `0` crashes, `0` NFZ hits, `0` invalid actions, avg CPU `2168.9 ms`.
