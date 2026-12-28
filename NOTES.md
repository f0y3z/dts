# Explanatory Video Notes — Decode the Storm (`TEAMCODE.py` / `hybrid_best`)

Use this outline for our 3–5 minute video (remember: **own voice or written captions only — no AI-generated voiceovers**; press `V` in Viewer v2 for Video Presentation Mode).

---

## 1. Before & After Scores (Public & Held-Out Benchmark)

### Public Scenarios (4 official maps, `0.70 * Avg + 0.30 * Min`)

| Scenario | Baseline (`bot.py`) | Final (`TEAMCODE.py`) | Gain | Final Breakdown (`Val / SLA / Eff / Safe / Early`) | Ops (`Deliv / Rec / Cr / NFZ / Inv`) |
| :--- | :---: | :---: | :---: | :--- | :--- |
| `pub_01_valley_ops` | `200.95` | **`665.50`** | `+464.55` | `282.3 / 148.2 / 95.8 / 125.0 / +14.2` | `98/145`, `0/0`, `0 / 0 / 0` |
| `pub_02_gale_corridor` | `176.90` | **`606.93`** | `+430.03` | `246.4 / 128.9 / 91.1 / 125.0 / +15.5` | `98/155`, `1/1`, `0 / 0 / 0` |
| `pub_03_cold_chain_surge` | `215.88` | **`668.54`** | `+452.66` | `281.8 / 148.3 / 98.4 / 125.0 / +15.0` | `115/160`, `1/1`, `0 / 0 / 0` |
| `pub_04_frontier_relay` | `100.22` | **`525.73`** | `+425.51` | `195.7 / 105.3 / 89.0 / 125.0 / +10.8` | `68/145`, `1/1`, `0 / 0 / 0` |
| **Public Aggregate** | **`151.51`** | **`589.39`** | **`+437.88`** | Avg `616.7`, Min `525.7` | **0 crashes (down from 36)** |

### Generalization Benchmark (`tester/` — 6 Tune + 6 Untouched Holdout Stress Maps)
- **Baseline (`bot.py`):** Tune Agg `104.88`, **Holdout Agg `101.89`**, `121` crashes across 16 maps.
- **Winner (`hybrid_best` / `TEAMCODE.py`):** Tune Agg **`483.66`**, **Holdout Agg `456.33`** (`+354.44` over baseline; Min holdout map `420.88`, never drops below `420`), **`0` crashes, `0` NFZ hits, `0` invalid actions** across all 16 maps, avg CPU `1.74 s` (limit `30 s`).

---

## 2. Strategy & Design Choices (35% of Video Rubric)

### Why `hybrid_best` Won Over Competing Architectures
We built and fairly benchmarked **7 distinct controller paradigms** (`safe_greedy`, `value_rate`, `batch_router`, `hybrid_best`, `auction`, `zone_fleet`, `relay`) on a separate tune/holdout suite before selecting the winner:

1. **Exact-Physics Safety & Wind-Compensated Steering (Foundation):**
   - `skyfleet.helpers.estimate_battery()` ignores wind drift and NFZ slowdowns; baseline crashed 8–10 drones per map (`fleet_safety = 0`).
   - We precompute wind schedules, wind-coupled storm trajectories with conservative surge radii, and active NFZ windows over a 56-tick horizon once per tick.
   - Clear corridors use an exact O(1) wind-compensated analytical model; hazard-adjacent legs run exact tick-by-tick angle-sweeping rollouts.
   - Aiming at the wind-compensated inner edge of `DELIVERY_RADIUS` (`18.5u`) and `HUB_DOCK_RADIUS` (`23.5u`) saves distance and battery on every leg without affecting `useful_work`.
   - **Key bug catch worth mentioning in video:** Initially, low-battery emergency RTB disabled storm avoidance (`avoid_storms=False`), causing drones to fly *through* 2.4x storms instead of taking a shorter-drain detour around the edge; comparing exact simulated drain for both options eliminated crashes completely. Also disabling storm-avoidance penalties when a hub/drop sits *inside* a storm prevented drones from stalling outside storm-covered hubs.

2. **Stateless Budget-Knapsack Fleet Drafting (`select_fleet`):**
   - Evaluates all feasible `(HEAVY, RUNNER, SCOUT)` combinations deterministically using budget, `max_fleet_size`, `charge_pads`, `initial_recon_zones`, and a map-agnostic **frontier spread score** (max distance from a 5x5 grid across `[100..900]^2` to the nearest hub).
   - Guarantees `>= 2 HEAVY` on budgets `>= 750` so `> 7.5 kg` cargo is never stranded, boosts `RUNNER` range on asymmetric/frontier maps (`pub_04`: `S3/R5/H2/$1090`), boosts fast `SCOUT`s on dense maps (`pub_02`: `S5/R3/H2/$1030`), places a `SCOUT` at the hub nearest the earliest recon zone, and wastes only `$10–$20` of budget.

3. **Unified Value-Rate + Multi-Order Batch Routing:**
   - Models the exact scoring curve: on-time delivery (`700` base + up to `+60` early slack on `CRITICAL`/`URGENT`) is **3.1x–3.4x** more valuable than late grace-window delivery (`225`), scaled by exact perishable freshness `max(0.35, 1 - decay * transit)` at projected delivery ticks.
   - Multi-seed cheapest insertion + deterministic 2-opt + priority/deadline ordering builds safe 1–4 stop batches, using a round-trip opportunity-cost shadow price so adding a nearby order never delays an earlier perishable `CRITICAL` past its SLA.

4. **Controlled One-at-a-Time Ablations (What Worked vs. Alternatives We Rejected):**
   - **Added `+zone_fleet` dynamic hub-demand & pad-congestion balancing -> KEPT (`+11.2` Public Agg, `+10.1` Tune Agg):** Tracking live `hub_demand / (hub_drone_load + 1)` and pad overflow stopped drones from clumping at low-demand forward hubs (like `H3` on `pub_04`) or queuing at 1-pad hubs (`hold_06_pad_crisis = 511.57`).
   - **Tested `+auction` global regret clearing -> REJECTED (`-6.1` Public Agg, `-0.4` Tune Agg):** Class-priority sequential claiming (Heavies when `>7.5 kg` waiting, then ascending payload) already prevented class-stealing with lower CPU and tighter worst-map performance.
   - **Tested `+relay` Heavy trunk feeder with 0-tick `UNLOAD -> LOAD` -> REJECTED (`-15.1` Public Agg, `-9.2` Tune Agg):** Although same-tick handoffs worked cleanly (drafting `HEAVY` first, 0 invalid actions), Heavy's `22 u/t` speed delayed deliveries and decayed perishables (since `first_loaded_tick` never resets on `UNLOAD`), whereas direct `RUNNER`/`SCOUT` trips landing at the forward hub delivered faster and higher-scoring.

---

## 3. Exact Replay Ticks Worth Showing (30% of Video Rubric)

Record in Viewer v2 using **`V`** (Video Presentation Mode) and optionally Compare Mode (`baseline` in Slot A vs `TEAMCODE.py` in Slot B):

1. **`pub_02_gale_corridor` — Ticks `24–32` (Fast Recon Sweep & Multi-Storm Avoidance):**
   - `R1` activates at tick `25`. Watch `D06_S` (`debug_label: rz_R1`) sweep its `160u` sensor radius across `R1` at **tick `28`** (only 3 ticks after activation!), immediately unlocking 6 hidden high-value orders while other drones route around storms and NFZs with `0` hits.
2. **`pub_03_cold_chain_surge` — Ticks `30–42` & `78–96` (Recon + Cold-Chain Batching + Blackout Pre-Charge):**
   - **Ticks `30–37`:** `D09_S` unlocks `R1` at **tick `36`** (6 hidden orders) while `D04_R`, `D05_R`, `D06_R` run 2-order batches (`ld_b2` at ticks `34`, `37`, `40`).
   - **Ticks `78–95`:** `H1` warns of its blackout (`start_tick=90..135`). Watch `D09_S` trigger `pre_bo_chg` at **ticks `80–84`** to top up before power cuts at tick `90`, and airborne drones route returns to powered hubs `H2`/`H3` throughout the outage (`115/160` delivered, `668.54` pts).
3. **`pub_04_frontier_relay` — Ticks `25–36` & `98–115` (Worst-Map Frontier Adaptation):**
   - **Ticks `25–33`:** `D08_S` scans `R1` at **tick `29`** (revealing 8 frontier orders), followed immediately by `D03_R` loading a **3-order batch (`ld_b3`)** at **tick `31`** and `D08_S` loading `ld_b2` at **tick `33`**.
   - **Ticks `100–112`:** Before `H3` blacks out at tick `110`, `D04_R` and `D07_R` pre-charge (`pre_bo_chg` at ticks `100–103`), while demand-balanced RTB spreads drones back across `H1`/`H2` (`525.73` vs baseline `100.22`, `+425.5` pts!).
4. **`pub_01_valley_ops` Compare Mode (`bot.py` vs `TEAMCODE.py`) — Ticks `1–15` & `120–180`:**
   - Show `D02_H` (`tick 1`) and `D01_H` (`tick 8`) launching immediate `ld_b2` multi-order batches while baseline starts crashing drones mid-map (`9` crashes, `200.95` vs our `0` crashes, `665.50`).

---

## 4. Generalization & Honest Weaknesses (35% combined: 20% Generalization + 15% Clarity/Honesty)

### Generalization Evidence
- Zero hardcoded map IDs, hub IDs, or coordinates; stateless `select_fleet`; 100% deterministic.
- Verified on 6 unseen held-out perturbed maps (`hold_01`–`hold_06`) covering `$760` tight budgets, 1-pad crisis (`hold_06_pad_crisis = 511.57`), rotating multi-blackouts (`hold_02 = 503.36`), 20% heavy cargo (`hold_03 = 486.71`), extra surging storms (`hold_04 = 448.83`), and 190-order hub-and-spoke surges (`hold_05 = 420.88`) — **0 crashes, 0 NFZ hits, 0 invalid actions across all 16 maps**.

### Honest Weaknesses & Remaining Limitations
1. **Conservative batching limits `energy_efficiency`:** Strict safety margins and myopic single-tick dispatch keep average batch size modest (`~1.1–1.2`), putting `energy_efficiency` around `89–98 / 175` (`eff_raw ~ 33–41`). Deeper 3–4 stop clustering (e.g., waiting 1–2 ticks for a nearby order to spawn or grouping drops by angular sector) could raise efficiency further.
2. **No multi-tick lookahead on charging/repositioning:** Decisions are reactive to currently visible `AVAILABLE` orders rather than predicting future order waves or reserving a pad for an incoming low-battery drone.
3. **Direct vs. Relay trade-off on extreme maps:** We kept direct delivery because `UNLOAD` relay hurt `public` and `tune` aggregates overall, though on a hypothetical map where all orders originate at a single corner hub `> 850u` from drops with only Scouts able to reach the far end, selective Heavy trunk relay could outperform direct trips.
4. **Storm-heavy CPU scaling:** On extreme 3-storm maps (`tune_05_storm_gauntlet`), CPU reaches `~4.1 s` (still `7x` below the `30 s` limit, but heavier than `~1 s` on calmer maps).

---

## 5. How AI Was Used (Transparent Workflow Credit)
- Used an AI coding agent as an engineering pair-programmer to:
  1. Audit `skyfleet/engine.py`, `validator.py`, `scoring.py`, and `security.py` against `docs/` to verify exact physics, battery crash thresholds, wind drift, and sandbox rules.
  2. Implement 7 competing controller architectures (`safe_greedy`, `value_rate`, `batch_router`, `hybrid_best`, `auction`, `zone_fleet`, `relay`) and run reproducible tune/holdout ablations through `tester/benchmark.py`.
  3. Inspect exact replay crash traces (identifying the storm-covered-hub stall bug and low-battery storm-detour bug) and verify security, determinism, and timing via `run.py --check --all`.
- Every reported metric, ablation decision, and replay tick was verified directly by executing the official `skyfleet` simulation engine locally.
