# Decode the Storm — Video & Engineering Notes (`NOTES.md`)

Winner shipped as [`TEAMCODE.py`](TEAMCODE.py): **`hybrid_best`** (`strategies/hybrid_best/bot.py`).

---

## 1. Before vs. After Scores (All 4 Public Maps + Perturbed Benchmarks)

Every score below comes directly from actual runs (`python run.py --bot TEAMCODE.py --check --all` and `python tester/benchmark.py --details`, recorded in [`tester/results_per_map.csv`](tester/results_per_map.csv) and [`tester/results_summary.csv`](tester/results_summary.csv)).

### Public Maps (`scenarios/`) — Baseline (`bot.py`) vs. Final Winner (`TEAMCODE.py`)

| Map | Baseline (`bot.py`) | `TEAMCODE.py` (`hybrid_best`) | Gain | Baseline Ops | `TEAMCODE.py` Ops | `TEAMCODE.py` Breakdown (`val / sla / eff / safe / early`) |
|---|---:|---:|---:|---|---|---|
| `pub_01_valley_ops` | `200.95` | **`693.27`** | **`+492.32`** | 28/145, **9 crashes** | 102/145 (91 on-time), **0 cr** | `297.45 / 157.03 / 98.10 / 125.0 / +15.69` |
| `pub_02_gale_corridor` | `176.90` | **`632.88`** | **`+455.98`** | 26/155, **8 crashes** | 101/155 (87 on-time), **0 cr**, 1/1 recon | `261.31 / 136.91 / 93.07 / 125.0 / +16.59` |
| `pub_03_cold_chain_surge` | `215.88` | **`681.26`** | **`+465.38`** | 38/160, **9 crashes** | 113/160 (99 on-time), **0 cr**, 1/1 recon | `288.16 / 154.37 / 98.45 / 125.0 / +15.28` |
| `pub_04_frontier_relay` | `100.22` | **`549.99`** | **`+449.77`** | 15/145, **10 crashes** | 72/145 (66 on-time), **0 cr**, 1/1 recon | `209.03 / 113.25 / 91.71 / 125.0 / +11.00` |
| **Public Aggregate (`0.7*Avg + 0.3*Min`)** | **`151.51`** | **`612.54`** | **`+461.03`** | **36 crashes** | **0 crashes, 0 NFZ, 0 invalid** | `max_wall <= 96.1 ms`, `total_cpu <= 3.48 s`, **100% deterministic** |

### Full 16-Map Fair Comparison (4 Public + 6 Tune + 6 Strictly Held-Out Maps)

All 8 controllers passed security, sandbox, draft, timing, and determinism checks:

| Rank | Strategy | Public Agg | Tune Agg (`maps_tune`) | **Holdout Agg (`maps_holdout`)** | All-16 Agg | Crashes (16 maps) | NFZ | Invalid | Avg CPU |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **1** | **`hybrid_best` (`TEAMCODE.py`)** | **`612.54`** | **`500.45`** | **`459.18`** | **`500.94`** | **`0`** | **`0`** | **`0`** | `2.35 s` |
| 2 | `zone_fleet` | `559.21` | `445.55` | `434.39` | `457.69` | `1` | `0` | `0` | `2.95 s` |
| 3 | `relay` | `533.70` | `454.97` | `433.29` | `460.62` | `0` | `0` | `0` | `3.13 s` |
| 4 | `batch_router` | `546.97` | `440.29` | `432.09` | `450.99` | `0` | `0` | `0` | `1.95 s` |
| 5 | `auction` | `546.77` | `450.83` | `430.32` | `457.26` | `0` | `0` | `0` | `3.37 s` |
| 6 | `safe_greedy` | `539.65` | `438.08` | `419.73` | `446.01` | `0` | `0` | `0` | `3.84 s` |
| 7 | `value_rate` | `536.42` | `443.31` | `413.82` | `447.69` | `0` | `0` | `0` | `2.44 s` |
| 8 | `baseline` (`bot.py`) | `151.51` | `104.88` | `101.89` | `107.44` | `121` | `2` | `0` | `0.003 s` |

---

## 2. Design Choices & Competing Alternatives Tested

### Core Architecture of `TEAMCODE.py` (`hybrid_best`)
1. **Exact-Physics Trajectory & Safety Engine (Zero-Crash Foundation):**
   - `skyfleet.helpers.estimate_battery()` ignores wind drift, storm multipliers (`2.4x` drain, `0.55x` speed), and NFZ penalties (`+6.0` drain, `0.70x` speed) — which is why `bot.py` crashed 8–10 drones per map (`121` across 16 maps).
   - Once per tick, `_build_env_tables()` precomputes exact wind forecasts, wind-coupled storm positions (`v + 0.15*wind` with `[0, 1000]` wall reflections and conservative `max(radius, target_radius)` during `WARNING`/`SURGE`), and active NFZ windows over a 56-tick horizon.
   - Steering aims at delivery/hub **edges** (`DELIVERY_RADIUS - 1.5`, `HUB_DOCK_RADIUS - 1.5`) with exact **crosswind crab-angle cancellation**, saving distance every leg; near hazards, an angle sweep strictly avoids NFZs and avoidable storms (while intentionally allowing entry when a destination hub itself lies inside a storm so drones never stall outside a storm-covered hub).
   - **O(1) Clear-Corridor Fast Path:** Legs whose segment does not intersect any swept storm/NFZ envelope use analytical wind-vector physics instead of tick-by-tick rollouts, keeping CPU at `1.1–3.5 s` per map (`max_wall <= 96 ms`).
   - **Two-Layer Survival Guard:** No trip starts without battery for every delivery + return to a powered hub + class/storm safety reserve, and airborne drones re-verify post-step return reachability before every move. On abort/emergency RTB, if the nearest powered hub exceeds available battery (`r_dr_p > bat - 3.0`), the drone safely lands at a closer unpowered hub (where docked `IDLE` costs `0.0` battery/tick) instead of dying en route.
2. **Value-Rate + Multi-Order Batch Router:**
   - Evaluates top 5 local seeds per docked drone and expands each to `4` stops (`HEAVY`), `3` (`RUNNER`), or `2` (`SCOUT`) via cheapest insertion + deterministic 2-opt + priority/deadline ordering variants.
   - Scores every complete trip by exact scoring math: priority weights (`4x/2x/1x`), perishable freshness decay, the on-time SLA cliff (`700` on-time vs `225` late), early-turnaround bonus (`+60` for `CRITICAL`/`URGENT`), `useful_work / battery` efficiency (`1900 * eff_ratio * len(seq)`), passive recon piggyback, and return-hub demand continuity, normalized by cycle time (flight + delivery + amortized charge ticks).
3. **Stateless Budget-Knapsack Fleet Draft (`select_fleet`):**
   - Enumerates all feasible `(HEAVY, RUNNER, SCOUT)` combinations under `fleet_budget` and `max_fleet_size`, adapting weights to geometric frontier spread (`_map_frontier_score` across a 5×5 grid), `total_pads`, and `initial_recon_zones`. Drafts `HEAVY` first, then `RUNNER`, then `SCOUT`, placing a `SCOUT` near the earliest recon zone and balancing hubs by `charge_pads`.
4. **Proactive Recon Sweeps:**
   - Because the engine checks `segment_intersects_circle(..., rz.x, rz.y, drone.sensor_radius)` against the zone **center** (ignoring visual `rz.radius`), Scouts (`sensor_radius = 160`) only sweep to the `156u` edge — saving ~320u round-trip and unlocking `100%` (`1/1`) of hidden CRITICAL order caches on maps 2, 3, and 4 within 2–3 ticks of activation.

### Competing Alternatives & Controlled Ablations (Tuned Strictly on `tune` + `public`)
We built 7 distinct controllers and tested adding ideas from `auction`, `zone_fleet`, and `relay` into `hybrid_best` **one at a time**, keeping only changes that improved `tune` + `public` ranking while keeping `maps_holdout/` strictly untouched:

| Ablation on `hybrid_best` | Public Agg | Tune Agg | Decision & Why |
|---|---:|---:|---|
| Core `hybrid_best` (`value_rate` + `batch_router` + recon + knapsack) | `589.39` | `483.66` | Baseline lead candidate (`0` crashes) |
| **+ Pre-charge lookahead** (wait `1–5` ticks on open pads when it unlocks a `>1.18x` rate trip/batch) + cargo-abort reachability guard | **`602.20`** (`+12.81`) | **`497.43`** (`+13.77`) | **KEPT.** Stopped drones with 55–70% battery from taking weak single orders when 2–4 ticks of charging unlocked high-value multi-order or long-range CRITICAL trips. |
| **+ `zone_fleet` 10-tick dynamic sector rebalancing (`ONLINE`-only return affinity)** | **`612.54`** (`+10.34`) | **`500.45`** (`+3.02`) | **KEPT.** Prevented hub clumping and deadhead repositioning without pulling drones toward `WARNING`/`OUTAGE` hubs. Generalized to untouched Holdout (`456.33 -> 459.18`). |
| + `auction` iterative regret clearing across docked drones | `575.14` (`-14.25`) | `482.84` (`-0.82`, 1 cr) | **REJECTED.** Disrupted class-specialized `HEAVY (>7.5 kg)` and `SCOUT -> RUNNER` assignment order. |
| + `relay` non-perishable `HEAVY -> RUNNER/SCOUT` 0-tick trunk handoff | `579.92` (`-22.28`) | `492.87` (`-4.56`) | **REJECTED.** Engine computes `useful_work` from immutable `origin_hub_id` (no extra work credit for relay), while 2-hop relay adds load/unload ticks and deadhead risk vs direct multi-stop Heavy batches. |
| + Pre-blackout full-pad evacuation (`evac_`) | `582.62` (`-19.58`) | `492.64` (`-4.79`) | **REJECTED.** Evacuating early wasted battery flying empty across the map instead of finishing local deliveries or parking cheaply. |
| + Endgame charge-amortization taper & lower charge gate (`endgame`) | `589.00` (`-0.39`) | `483.51` (`-0.15`) | **REJECTED.** Slightly lowered late-game batch quality with no net gain. |

---

## 3. Replay Ticks Worth Showing in the Video

Generate replays locally for the web viewer (`viewer/index.html`) with:
```bash
python run.py --bot TEAMCODE.py --all --replay
python run.py --bot bot.py --scenario scenarios/pub_04_frontier_relay.json --replay
```

1. **Before vs. After Stark Contrast — `pub_04_frontier_relay` (`100.22` vs `549.99`, 5.5× score):**
   - Show `bot.py` crashing all **10/10** drones by mid-game (`0/125` safety), then switch to `TEAMCODE.py`:
   - **Ticks `25–35`:** `D08_S` dispatches immediately on `rz_R1` (`t=25..27`), scans the hidden cache via its `160u` sensor edge, and immediately triggers a **3-order Runner batch** (`D03_R`, `ld_b3`: `HO003, HO001, HO005`, `5.9 kg` at `t=31`) plus a 2-order Scout batch (`D08_S` at `t=33`).
   - **Ticks `80–150`:** `NFZ-1` activates across the central frontier corridor at `t=80` (0 violations), then at **`t=100–103`** (`pre_bo_chg`), `D08_S` and `D06_R` proactively fill their batteries on `H3` pads right before `H3`'s blackout (`t=110–150`). During the 40-tick outage, drones route cleanly to `ONLINE` hubs `H1`/`H2` (`0` crashes).
2. **High-Throughput Batching & NFZ Avoidance — `pub_01_valley_ops` (`693.27`, 102/145 delivered):**
   - **Ticks `1–12`:** Opening Heavy batches (`D02_H` `8.0 kg` pair at `t=1`, `D01_H` `12.9 kg` pair at `t=8`) alongside instant hub rebalancing (`repo_H2`).
   - **Ticks `75–105`:** `NFZ-1` activates dead-center over the valley `(510, 390, r=80)` — drones smoothly hug the boundary with `0` hits while `D04_R` runs a full `7.5 kg` paired batch at `t=98`.
   - **Ticks `228–239`:** Clean endgame deliveries (`t=230, 232, 235`) with every drone landing safely before tick 240.
3. **Crosswind Gale Steering + Recon + 3-Order Heavy Batch — `pub_02_gale_corridor` (`632.88`):**
   - **Ticks `25–32`:** `D06_S` sweeps `rz_R1` (`t=25..27`), unlocking hidden orders batched immediately by `D04_R` (`t=30`) and `D02_H` (`t=31`, `10.2 kg`).
   - **Ticks `45–80` & `140–175`:** Dual corridor NFZs (`NFZ-1`, `NFZ-2`) plus drifting storms + gale crosswinds — crab-angle aiming and angle-sweep detours maintain `0` crashes / `0` NFZ hits.
   - **Ticks `202–238`:** `D02_H` runs a 3-order `12.5 kg` batch (`ld_b3` at `t=202`) and `D04_R` completes a clutch tick-`238` delivery.
4. **Cold-Chain Perishables & Pre-Blackout Charging — `pub_03_cold_chain_surge` (`681.26`, 113/160 delivered, 99 on-time):**
   - **Ticks `30–42`:** `D09_S` sweeps `rz_R1` (`t=30..32`), followed by consecutive 2-order cold-chain batches (`t=34, 37, 41`).
   - **Ticks `81–105`:** `D04_R` and `D09_S` execute `pre_bo_chg` on `H1` (`t=81..84`) right before `H1`'s `t=90` blackout, maintaining high throughput through the outage.

---

## 4. Known Weaknesses & Docs-vs-Engine Findings

### Weaknesses of `TEAMCODE.py`
1. **Conservative Battery Reserve on Deep Frontier Maps:** Our safety floor (`max(8.0, 0.08*max_bat + 0.10*drain) + 5.5` near storms) guarantees `0` crashes across all 16 maps (winning `125/125` Fleet Safety every time), at the cost of turning down some marginal deep-frontier trips (`pub_04: 549.99`, `hold_05_mega_hub_spoke: 419.14`).
2. **Myopic 1-Trip Lookahead (No Global Multi-Wave Scheduling):** Each docked drone optimizes its next trip + return-hub continuity + 10-tick sector affinity, rather than solving a global multi-period VRP across future spawn waves. On extreme heavy-order hub-and-spoke maps (`hold_05`) or extreme pad-crisis maps (`hold_06`), `auction` (`422.63` on `hold_05`) and `batch_router` (`510.90` on `hold_06`) narrowly edged `hybrid_best` on single maps, though `hybrid_best` led by `+24.79` pts on Holdout Aggregate overall.
3. **Conservative Swept-Storm Envelope:** Using `rf + 42u` for fast clear-corridor detection can trigger tick-by-tick rollouts on dense multi-storm maps (`tune_05_storm_gauntlet`: `5.86 s` CPU, still `< 20%` of the `30 s` budget).

### Engine vs. Docs Discrepancies Caught by Reading `skyfleet/` Source
1. **Non-list `decide()` return (`run.py` vs. PDF Guide p. 8):** The PDF Guide lists non-list return under invalid actions (`+1 invalid`), whereas `run.py` raises `TypeError` (fatal `RUNTIME` error -> `0.0` score, matching `API_REFERENCE.md`). Similarly, `select_fleet()` returning a `tuple` fails `type(raw_draft) is not list` in `run.py` even though `validator.py` accepts `tuple`. We always return strict `list`.
2. **Passive Recon Radius (`engine.py`):** `recon_zone["radius"]` is visual-only; the engine checks `segment_intersects_circle` from drone movement to the zone **center** using `drone["sensor_radius"]` ONLY while `active_tick <= tick <= expire_tick`.
3. **Always-Applied Wind Drift & Airborne `DELIVER` Crash (`engine.py`):** `0.35 * wind` is added on `MOVE` even when within 1 tick of the target, and airborne `DELIVER` costs `0.3 * storm_mult` (+ `6.0` in active NFZ) checked *before* delivery completes — so a drone with `< drain` crashes without delivering.
4. **Observation Rounding (`engine.py`):** `get_observation()` rounds coordinates, battery, and payload weight to 3 decimal places while the engine enforces exact float comparisons (`battery + 1e-6 < drain`), reinforcing the need for a hard numeric safety buffer.
5. **Storm Surge Telemetry (`engine.py`):** `state["storms"]` omits exact surge `start_tick`/`end_tick`, exposing only `surge_status`, `radius`, `base_radius`, and `target_radius` (5-tick smooth ramp) — so we conservatively use `max(radius, target_radius)` whenever `surge_status` is `WARNING` or `SURGE`.

---

## 5. How AI Was Used

- **Codebase & Engine Audit:** Used an AI coding agent (Antigravity) to inspect `skyfleet/engine.py`, `helpers.py`, `scoring.py`, `security.py`, `validator.py`, `run.py`, and all docs, surfacing the exact engine physics rules and docs-vs-engine discrepancies above.
- **Benchmark Harness & Stress-Test Design:** Built a deterministic perturbed-map generator (`tester/generate_maps.py`, fixed seeds `1001–1006` for `tune` and `2001–2006` for `holdout`) and compliance runner (`tester/benchmark.py`) enforcing AST security, sandboxing, timing limits, and determinism.
- **Iterative Strategy Exploration & Scientific Ablation:** Implemented 7 distinct competing architectures (`safe_greedy`, `value_rate`, `batch_router`, `hybrid_best`, `auction`, `zone_fleet`, `relay`), traced actual failure replays to fix root-cause bugs (e.g., storm-covered hub stalling and unreachable-powered-hub RTB traps), and ran controlled one-at-a-time ablations strictly on `tune` + `public` before validating once on the untouched `holdout` suite.
- **Verification Discipline:** Every score, crash count, timing metric, and replay tick reported here was directly executed and verified via `python tester/benchmark.py --details` and `python run.py --bot TEAMCODE.py --check --all`; no synthetic or estimated numbers were used.
