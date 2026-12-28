# Decode the Storm — Fair Strategy Benchmark Harness (`tester/`)

This directory contains the deterministic perturbed-map generator, the one-command fair evaluation harness, and the recorded CSV outputs comparing root `bot.py` (`baseline`) against all 7 competing controllers in `strategies/`.

## How to Run

From inside the `dts/` directory:

```bash
# Regenerate all 12 perturbed maps deterministically (optional; already generated)
python tester/generate_maps.py

# Run EVERY strategy + baseline across all 16 maps (4 public + 6 tune + 6 holdout)
# Enforces AST security, sandboxed execution, draft validation, CPU/wall limits,
# and frame-by-frame determinism, then writes results_per_map.csv & results_summary.csv.
python tester/benchmark.py --details

# Fast targeted runs (does not overwrite full CSVs)
python tester/benchmark.py --suite tune --only hybrid_best,zone_fleet --skip-determinism
python tester/benchmark.py --suite public --only baseline,hybrid_best
```

## Scenario Splits & Perturbations

To avoid overfitting to the 4 public maps, tuning and ablations were run strictly on `maps_tune/` (plus `scenarios/` diagnostics), while `maps_holdout/` remained strictly held-out for the final fair ranking.

| Suite | Count | Seeds | Perturbations Applied (`tester/generate_maps.py`) |
|---|---:|---|---|
| `public` (`scenarios/`) | 4 | Official | `pub_01_valley_ops`, `pub_02_gale_corridor`, `pub_03_cold_chain_surge`, `pub_04_frontier_relay` |
| `tune` (`maps_tune/`) | 6 | `1001–1006` | `tune_01_tight_budget` ($800, -1 pad, +1 BO), `tune_02_heavy_gale` ($960, 1.22x wt, 1.15x wind), `tune_03_rotating_blackout` ($860, cap 2 pads, +2 BO, +20 orders), `tune_04_frontier_squeeze` ($920, -1 pad, moved recon), `tune_05_storm_gauntlet` ($940, +1 storm, +25 orders), `tune_06_relay_surge` ($1000, +2 BO, +40 orders) |
| `holdout` (`maps_holdout/`) | 6 | `2001–2006` | `hold_01_low_budget_valley` ($760, -1 pad, +20 orders), `hold_02_gale_blackout` ($900, 1.20x wind, +2 BO, moved recon), `hold_03_cold_heavy` ($880, 1.25x wt, 20% heavy boost, +2 BO), `hold_04_deep_frontier` ($920, -1 pad, +2 BO, +1 storm), `hold_05_mega_hub_spoke` ($980, 1.22x wt, 22% heavy boost, +45 orders), `hold_06_pad_crisis` ($880, 1 pad/hub cap, +2 BO, +30 orders) |

## Disqualification & Ranking Rules

- Any controller failing AST security (`skyfleet.security.validate_bot_source`), sandbox loading, fleet draft validation, runtime limits (`5s` init CPU, `30s` total `decide()` CPU, `2s` per-tick wall clock), or repeated-run determinism is **disqualified** and placed at the bottom of the leaderboard.
- Qualified controllers are ranked strictly on **`0.70 * Average + 0.30 * Worst`** on the held-out suite (`holdout_agg`), matching the official round aggregation formula (`skyfleet.scoring.aggregate_round_scores`).

## Strategy Comparison Table (Actual Final 16-Map Run)

Source CSVs: [`results_summary.csv`](results_summary.csv) and [`results_per_map.csv`](results_per_map.csv).

| Rank | Strategy | Status | Public Agg (Avg / Min) | Tune Agg (Avg / Min) | **Holdout Agg (Avg / Min)** | All-16 Agg (Avg / Min) | Crashes | NFZ | Invalid | Avg CPU |
|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **1** | **`hybrid_best`** | **PASS** | **`612.54`** (`639.4 / 550.0`) | **`500.45`** (`526.8 / 439.1`) | **`459.18`** (`476.3 / 419.1`) | **`500.94`** (`536.0 / 419.1`) | **`0`** | **`0`** | **`0`** | `2354.5 ms` |
| 2 | `zone_fleet` | PASS | `559.21` (`574.6 / 523.3`) | `445.55` (`474.0 / 379.2`) | `434.39` (`453.1 / 390.7`) | `457.69` (`491.3 / 379.2`) | `1` | `0` | `0` | `2946.3 ms` |
| 3 | `relay` | PASS | `533.70` (`567.3 / 455.4`) | `454.97` (`475.1 / 408.1`) | `433.29` (`449.5 / 395.6`) | `460.62` (`488.5 / 395.6`) | `0` | `0` | `0` | `3132.8 ms` |
| 4 | `batch_router` | PASS | `546.97` (`564.1 / 507.1`) | `440.29` (`475.2 / 358.8`) | `432.09` (`456.8 / 374.6`) | `450.99` (`490.5 / 358.8`) | `0` | `0` | `0` | `1953.1 ms` |
| 5 | `auction` | PASS | `546.77` (`568.5 / 496.1`) | `450.83` (`471.0 / 403.8`) | `430.32` (`448.4 / 388.1`) | `457.26` (`486.9 / 388.1`) | `0` | `0` | `0` | `3370.1 ms` |
| 6 | `safe_greedy` | PASS | `539.65` (`566.5 / 477.1`) | `438.08` (`464.5 / 376.4`) | `419.73` (`445.2 / 360.2`) | `446.01` (`482.8 / 360.2`) | `0` | `0` | `0` | `3842.8 ms` |
| 7 | `value_rate` | PASS | `536.42` (`565.8 / 467.8`) | `443.31` (`475.3 / 368.7`) | `413.82` (`434.1 / 366.5`) | `447.69` (`482.5 / 366.5`) | `0` | `0` | `0` | `2438.5 ms` |
| 8 | `baseline` (`bot.py`) | PASS | `151.51` (`173.5 / 100.2`) | `104.88` (`126.9 / 53.5`) | `101.89` (`132.8 / 29.7`) | `107.44` (`140.8 / 29.7`) | `121` | `2` | `0` | `2.9 ms` |

## Per-Map Score Breakdown (Public & Holdout)

### Public Maps (`scenarios/`)
| Strategy | `pub_01_valley_ops` | `pub_02_gale_corridor` | `pub_03_cold_chain_surge` | `pub_04_frontier_relay` | **Public Agg** |
|---|---:|---:|---:|---:|---:|
| **`hybrid_best`** | **`693.27`** | **`632.88`** | **`681.26`** | **`549.99`** | **`612.54`** |
| `zone_fleet` | `639.75` | `535.25` | `600.23` | `523.26` | `559.21` |
| `batch_router` | `578.12` | `566.03` | `605.11` | `507.05` | `546.97` |
| `auction` | `650.46` | `524.21` | `603.27` | `496.06` | `546.77` |
| `safe_greedy` | `633.26` | `543.61` | `611.98` | `477.05` | `539.65` |
| `value_rate` | `627.70` | `563.21` | `604.51` | `467.84` | `536.42` |
| `relay` | `619.25` | `574.18` | `620.21` | `455.40` | `533.70` |
| `baseline` | `200.95` | `176.90` | `215.88` | `100.22` | `151.51` |

### Held-Out Maps (`tester/maps_holdout/`)
| Strategy | `hold_01` | `hold_02` | `hold_03` | `hold_04` | `hold_05` | `hold_06` | **Holdout Agg** |
|---|---:|---:|---:|---:|---:|---:|---:|
| **`hybrid_best`** | `472.88` | **`520.73`** | `473.36` | **`463.50`** | `419.14` | `508.43` | **`459.18`** |
| `zone_fleet` | `454.91` | `466.54` | `475.00` | `438.78` | `390.66` | `492.91` | `434.39` |
| `relay` | `468.06` | `489.56` | `486.79` | `395.55` | `398.47` | `458.34` | `433.29` |
| `batch_router` | **`479.89`** | `489.08` | **`488.33`** | `374.55` | `397.73` | **`510.90`** | `432.09` |
| `auction` | `460.03` | `458.77` | `464.61` | `388.05` | **`422.63`** | `496.55` | `430.32` |
| `safe_greedy` | `472.69` | `453.07` | `480.81` | `360.23` | `401.16` | `503.44` | `419.73` |
| `value_rate` | `466.15` | `439.83` | `486.23` | `366.52` | `406.15` | `439.70` | `413.82` |
| `baseline` | `120.86` | `168.10` | `180.09` | `29.68` | `93.76` | `204.53` | `101.89` |
