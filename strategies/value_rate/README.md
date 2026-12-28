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
- Fast (`2438.5 ms` avg CPU per map, well within the 30 s budget) and stronger than `safe_greedy` on Tune (`443.31` vs `438.08`) and All-16 (`447.69` vs `446.01`).

## Weaknesses
- Single-order trips only, capping `energy_efficiency` and throughput on dense/heavy maps (`Holdout Agg = 413.82`, trailing `safe_greedy`'s `419.73` due to lower `hold_06_pad_crisis` throughput).
- No proactive recon zone scanning.

## Benchmark Results (Final 16-Map Run)
- **Public Agg (`0.7*Avg + 0.3*Min`):** `536.42` (Avg `565.82`, Min `467.84`) — Maps 1–4: `627.70`, `563.21`, `604.51`, `467.84`
- **Tune Agg:** `443.31` (Avg `475.29`, Min `368.70`)
- **Holdout Agg:** `413.82` (Avg `434.10`, Min `366.52`)
- **All-16 Agg:** `447.69` (Avg `482.47`, Min `366.52`)
- **Totals across all 16 maps:** `0` crashes, `0` NFZ hits, `0` invalid actions, avg CPU `2438.5 ms`.
