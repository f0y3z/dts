# Decode the Storm — Strategy Benchmark Harness

## Overview
This folder contains a deterministic stress-test map generator and a single-command fair benchmark harness that evaluates root `bot.py` (`baseline`) and every controller under `strategies/<name>/bot.py` across:
- **`public` (4 maps):** Official public maps in `scenarios/`.
- **`tune` (6 maps):** Fixed-seed perturbed copies (`tester/maps_tune/`, seeds `1001–1006`) used for strategy development and ablations (tighter budgets, fewer pads, heavier cargo, moved drops/hazards/recons, extra storms, extra blackouts, higher order counts).
- **`holdout` (6 maps):** Separate fixed-seed perturbed copies (`tester/maps_holdout/`, seeds `2001–2006`) kept strictly untouched during tuning for unbiased final ranking.

Every strategy is checked against:
1. AST security & allowed imports (`skyfleet.security.validate_bot_source`)
2. Sandboxed loading & `select_fleet()` validation (`DRAFT_INVALID` disqualifies)
3. Runtime limits (`init_cpu <= 5,000 ms`, `decide_cpu <= 30,000 ms`, `max_tick_wall <= 2,000 ms`)
4. Frame-by-frame & event-log determinism across fresh sandboxed reloads

Strategies are ranked by **`0.70 * Avg + 0.30 * Worst`** on the held-out suite (`holdout`), with disqualified entries placed at the bottom.

## How to Run

From the repository root (`dts/`):

```bash
# Regenerate perturbed tune & holdout maps (deterministic fixed seeds)
py tester/generate_maps.py

# Run the full fair benchmark across all strategies and all 16 maps, saving CSVs
py tester/benchmark.py --suite all --rank-by holdout

# Include per-map table in terminal output
py tester/benchmark.py --suite all --rank-by holdout --details

# Fast targeted run on tuning maps only during iteration
py tester/benchmark.py --suite tune --only baseline,hybrid_best --details
```

Results are automatically written to:
- `tester/results_summary.csv`
- `tester/results_per_map.csv`

## Final Comparison Table

Ranked by **`Holdout Agg = 0.70 * Avg + 0.30 * Worst`** (all numbers verified from `tester/results_summary.csv` and `tester/results_per_map.csv`):

| Rank | Strategy | Status | Public Agg (Avg / Min) | Tune Agg (Avg / Min) | Holdout Agg (Avg / Min) | All-16 Agg | Crashes | NFZ Hits | Invalid | Avg CPU |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1** | **`hybrid_best`** | PASS | **589.39** (616.7 / 525.7) | **483.66** (506.3 / 430.8) | **456.33** (471.5 / 420.9) | **490.87** | **0** | **0** | **0** | 1742.2 ms |
| 2 | `hybrid_pro` | PASS | 589.28 (608.8 / 543.7) | 477.96 (507.6 / 408.8) | 452.35 (476.0 / 397.1) | 483.88 | 1 | 1 | 0 | 1866.2 ms |
| 3 | `relay` | PASS | 525.02 (562.7 / 437.1) | 437.88 (466.6 / 370.9) | 433.29 (449.5 / 395.6) | 450.21 | 2 | 0 | 0 | 2252.9 ms |
| 4 | `batch_router` | PASS | 546.97 (564.1 / 507.1) | 440.29 (475.2 / 358.8) | 432.09 (456.8 / 374.6) | 450.99 | 0 | 0 | 0 | 1511.7 ms |
| 5 | `auction` | PASS | 546.77 (568.5 / 496.1) | 450.83 (471.0 / 403.8) | 430.32 (448.4 / 388.1) | 457.26 | 0 | 0 | 0 | 2426.8 ms |
| 6 | `zone_fleet` | PASS | 559.21 (574.6 / 523.3) | 442.19 (469.2 / 379.2) | 429.62 (446.3 / 390.7) | 454.64 | 1 | 0 | 0 | 2926.8 ms |
| 7 | `value_rate` | PASS | 536.42 (565.8 / 467.8) | 443.31 (475.3 / 368.7) | 413.82 (434.1 / 366.5) | 447.69 | 0 | 0 | 0 | 1796.9 ms |
| 8 | `safe_greedy` | PASS | 539.22 (566.2 / 476.1) | 439.99 (464.8 / 382.2) | 405.31 (439.9 / 324.6) | 433.95 | 1 | 0 | 0 | 2477.5 ms |
| 9 | `baseline` (`bot.py`) | PASS | 151.51 (173.5 / 100.2) | 104.88 (126.9 / 53.5) | 101.89 (132.8 / 29.7) | 107.44 | 121 | 2 | 0 | 4.9 ms |

### Winner (`hybrid_best` / `TEAMCODE.py`) Per-Map Breakdown

| Suite | Scenario | Score | Deliveries | Recon | Crashes | NFZ | Invalid | CPU (ms) | Drafted Fleet |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| public | `pub_01_valley_ops` | 665.50 | 98/145 | 0/0 | 0 | 0 | 0 | 1296.9 | S3/R4/H2/$980 |
| public | `pub_02_gale_corridor` | 606.93 | 98/155 | 1/1 | 0 | 0 | 0 | 2421.9 | S5/R3/H2/$1030 |
| public | `pub_03_cold_chain_surge` | 668.54 | 115/160 | 1/1 | 0 | 0 | 0 | 859.4 | S3/R4/H2/$980 |
| public | `pub_04_frontier_relay` | 525.73 | 68/145 | 1/1 | 0 | 0 | 0 | 1500.0 | S3/R5/H2/$1090 |
| tune | `tune_01_tight_budget` | 584.82 | 78/145 | 0/0 | 0 | 0 | 0 | 1140.6 | S2/R3/H2/$790 |
| tune | `tune_02_heavy_gale` | 509.94 | 73/155 | 1/1 | 0 | 0 | 0 | 2546.9 | S4/R3/H2/$950 |
| tune | `tune_03_rotating_blackout` | 546.05 | 99/180 | 1/1 | 0 | 0 | 0 | 718.8 | S4/R2/H2/$840 |
| tune | `tune_04_frontier_squeeze` | 430.79 | 45/145 | 1/1 | 0 | 0 | 0 | 1859.4 | S2/R4/H2/$900 |
| tune | `tune_05_storm_gauntlet` | 531.64 | 95/180 | 1/1 | 0 | 0 | 0 | 4109.4 | S5/R2/H2/$920 |
| tune | `tune_06_relay_surge` | 434.64 | 62/185 | 1/1 | 0 | 0 | 0 | 1531.2 | S3/R4/H2/$980 |
| holdout | `hold_01_low_budget_valley` | 457.81 | 68/165 | 0/0 | 0 | 0 | 0 | 906.2 | S3/R2/H2/$760 |
| holdout | `hold_02_gale_blackout` | 503.36 | 76/155 | 1/1 | 0 | 0 | 0 | 2484.4 | S3/R3/H2/$870 |
| holdout | `hold_03_cold_heavy` | 486.71 | 87/185 | 1/1 | 0 | 0 | 0 | 562.5 | S3/R3/H2/$870 |
| holdout | `hold_04_deep_frontier` | 448.83 | 60/170 | 1/1 | 0 | 0 | 0 | 2265.6 | S2/R4/H2/$900 |
| holdout | `hold_05_mega_hub_spoke` | 420.88 | 56/190 | 1/1 | 0 | 0 | 0 | 1234.4 | S3/R4/H2/$980 |
| holdout | `hold_06_pad_crisis` | 511.57 | 91/185 | 1/1 | 0 | 0 | 0 | 2437.5 | S3/R3/H2/$870 |
