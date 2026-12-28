Decode December · Final Round

## DECODE THE STORM

Draft a fleet of drones and write one Python controller that runs

online across unseen disaster maps.

Duration

Podium

Stack

Weighting

60 / 10 / 30

5 Hours

Top 3

Python 3.9+


## Overview & Quickstart

Build window

Podium finish

In this scenario, a disaster hits a region with supply hubs, shifting winds, storms, and no-fly

zones. Orders keep spawning for 240 ticks, and there are too many for any fleet to finish them all.

Your goal: pick the right mix of drones at the start, then write one Python controller that tells each

drone where to go every tick. Focus on high-value deliveries, keep your drones charged, and finish orders on time. You can use AI coding tools during the round.

## Run your first simulation

```
\# Run inside participant/ and open Viewer
py run.py --scenario pub_01_valley_ops --view
# Score across all 4 public maps
py run.py --all
# Check security, draft, timing, and determinism
py run.py --check --all
```

Requires Python 3.9+ (numpy is optional). Use py on Windows, or python3 on macOS and Linux.

Gale Corridor (pub_02_gale_corridor, tick 62) showing storm S1, active NFZ-1, four hubs, waiting orders, and the

live score panel.


At tick 0, draft 1 to 14 drones within the map's credit budget and place each at any starting

hub. Return None from select_fleet() to use the default fleet.

Scout

## Runner

110 credits

Balanced everyday delivery

drone

Speed

Payload

Battery

Base drain

Sensor

## Heavy

150 credits

Heavy cargo and multi-

order batches

Speed

Payload

Battery

Base drain

Sensor

80 credits

Fast courier with the widest

recon sensor

Speed

42 u/t

32 u/t

22 u/t

Payload

4.0 kg

7.5 kg

16.0 kg

Battery

85

115

155

Base drain

0.9 / t

1.1 / t

1.5 / t

Sensor

160 u

100 u

80 u

Draft order becomes execution order. Drones receive IDs in the exact order you list them (D01_S,

D02_R, D03_H…) and act in that same order every tick. An invalid draft scores 0 on that map.


Every icon in Viewer maps directly to one rule on the map.

## Hub & charging pads

Dock within 25 u. Restores

+9 battery per tick on open pads.

## Standard & heavy

1× reward weight. Over 4 kg

needs Runner or Heavy; over 7.5 kg needs Heavy.

## Surging storm

Slows speed (0.55×) and

spikes drain (2.4×). Drifts with the wind.

## Recon zone

Sweep your sensor across

the center to unlock hidden orders.

## Blackout hub

Charging stops during

outage. Loading, unloading, and resting continue.

## Urgent & cold-chain

2× Urgent or 4× Critical.

Perishables lose freshness once loaded.

## No-fly zone (NFZ)

Warns first, then activates.

Entering costs +6 drain and halves speed.

## Crashed drone

Permanent loss for the rest

of the map. Carried cargo fails.


Section 4

## How a Tick Runs

Every run is deterministic. Ticks 0 through 239 follow five fixed steps:

- 01 Validate actions. One valid action per drone. Duplicates or invalid calls are dropped and counted.

- 02 Execute in fleet order. Drones act one by one in draft order (D01, D02, …). Crashed drones skip.

- 03 Assign charging pads. Open pads go to the lowest battery percentage first (ties broken by ID). Outage hubs return no power.

- 04 Record replay frame. Saves positions, statuses, and events for Viewer.

- 05 Advance the world. Wind shifts, storms drift and surge, blackouts toggle, new orders spawn, and expired orders drop.

240 ticks

## Same-tick relay handoff

*→*

→

*unload*

load

D01_H

Hub H2

D02_S

Because actions run in draft order, an earlier drone unloading and a later drone loading finishes in 0 ticks.

Reversing that order fails the load.


You do not need to memorize formulas. Here is what changes on the map, how early you

see it coming, and how to react.

| Mechanic | Heads-up | What happens |
| --- | --- | --- |
| Wind | 20 ticks | Gently pushes moving drones by 0.35× wind speed. Plan ahead |
|   |   | with wind_forecast. |
| Storms | 10 ticks | Flying through costs 2.4× battery and starting inside slows |
|   | before surge | speed to 0.55×. Storms also drift slowly with wind. |
| No-fly zones | 15 ticks | Cross an active zone and you take +6 battery drain, half speed, |
|   |   | and a safety penalty. |
| Blackouts | 15 ticks | Charging pauses during an outage. Loading, unloading, and |
|   |   | resting at the hub still work. |
| Perishables | On pickup | Value drops gently after the first pickup, down to a 35% floor. |
|   |   | Relaying does not reset the clock. |
| Recon zones | Tick 0 | Fly your sensor across the center point to unlock hidden orders. |
|   |   | They always count in total possible score. |

## Battery in plain words

Every move pays your drone's base drain, plus distance (0.035 per unit), plus cargo weight (0.12 per

kg). Storms multiply that cost by 2.4, and active NFZs add +6.

Watch your battery margin. Drain is subtracted before docking. Running out mid-move crashes

the drone even right outside a hub. Landing on exact 0 survives, while hovering at 0 crashes.

Exact formula: drain = (base + 0.035·dist + 0.12·weight) · storm + nfz. Deliveries work within 20 u;

hub actions work within 25 u.


Everything lives in one Python file defining SkyFleetController. Keep select_fleet() stateless.

Once your draft passes validation, the runner creates a fresh instance for __init__() and decide().

```
from __future__ import annotations
from skyfleet.helpers import DELIVERY_RADIUS, HUB_DOCK_RADIUS, distance
class SkyFleetController:
def select_fleet(self, config: dict) -> list[dict] | None:
# Optional: pick 1..14 drones, or return None for default fleet
return [{"drone_class": "RUNNER", "home_hub": config["hubs"][0]["id"]}]
def __init__(self, config: dict) -> None:
self.hubs = {h["id"]: h for h in config["hubs"]}
def decide(self, state: dict) -> list[dict]:
return [] # one action dict per drone
```

## Built-in helpers

Import from skyfleet.helpers:

```
distance · segment_intersects_circle
in_storm · intersects_storm
in_nfz · intersects_nfz · eta_ticks
estimate_battery · nearest_hub
```

## Label decisions in replays

Add an optional debug_label (up to 32 chars) to

any action. It never affects your score and makes replays easy to read.

```
{
"type": "MOVE",
reachable_hubs · DRONE_SPECS "drone_id": "D01_S",
slowdowns, so add a small margin.
"x": 760, "y": 240, estimate_battery() ignores wind and NFZ
"debug_label": "rz1_scan"
}
```


Return a plain list of action dicts each tick. Any drone you leave out behaves as IDLE.

| Type | Fields | Range & drain |
| --- | --- | --- |
| MOVE | drone_id, x, y | Finite coords in 0 to 1000. Move drain plus |
|   |   | wind drift. |
| LOAD | drone_id, hub_id, order_ids | Within 25 u of hub. Fits max payload. 0 drain. |
| UNLOAD | drone_id, hub_id, order_ids | Within 25 u of hub. Drops cargo for relay. 0 |
|   |   | drain. |
| DELIVER | drone_id, order_id | Within 20 u of drop. 0.3× storm airborne (+6 in |
|   |   | NFZ), 0 at a hub. |
| CHARGE | drone_id, hub_id | Within 25 u of hub. +9/tick if powered and pad |
|   |   | is free. |
| IDLE | drone_id | 0 drain docked; 0.6× storm hovering (+6 in |
|   |   | NFZ). |

## What counts as an invalid action

Invalid actions are dropped for that tick and count slightly against fleet safety:

- Non-list decide() return, non-dict entries, unknown type or drone ID, or commanding one drone twice.

- Moving to NaN, infinity, or coordinates outside 0 to 1000.

- Using LOAD, UNLOAD, or CHARGE farther than 25 u from the hub.

- Empty order_ids, unknown order IDs, or loading overweight, unavailable, or wrong-hub orders.

- Delivering an order not in cargo, or farther than 20 u from its drop point.


## Rules & Sandbox

## Allowed

- One Python file with all helpers inside.

- AI assistants, agents, and local tuning scripts.

- Allowed stdlib modules, safe numpy, and helpers.

- Fixed-seed random.Random(seed) in __init__.

- Literal getattr(obj, "attr").

## Allowed imports

## Not allowed

- Multiple files or edits to engine/scenario folders.

- Imports like os, sys, subprocess, socket, io.

- Builtins like open, eval, exec, compile, dir, setattr.

- Dunder/frame access or SystemExit.

- Sharing or copying another team's bot.

```
__future__ · math · heapq · collections · itertools · statistics · random
dataclasses · typing · functools · bisect · copy · enum · json
numpy (excluding ctypeslib, f2py, distutils, testing, npyio)
skyfleet.helpers (use from … import … or import … as h)
```

## Runtime limits

| Phase | Limit | If exceeded |
| --- | --- | --- |
| Load + draft + init |   | 5,000 ms CPU 0 on that map only |
| Total decide (240 ticks) |   | 30,000 ms CPU Average 125 ms per tick |
| Single tick wall clock | 2,000 ms wall | 0 on that map only |

Quick tip: Avoid naming a local variable open = [] (for example, an A* frontier list). Blocked builtin names

are rejected even when used as variable names. Use frontier = [] instead.


## Final Round Weighting

Your final score blends unseen maps, practice maps, and your short video.

Private hidden maps7 unseen maps

Tests whether your controller generalizes to new layouts, budgets, and hazards.

Explanatory video3–5 minutes · page 14

Scored out of 100%, rewarding clear reasoning, real replays, and honesty.

Public maps4 practice maps

The four maps included locally for testing and debugging.

60%

30%

10%

70% Average

+

30% Worst map

Each map set

60% Private

+

10% Public

+

30% Video

Final score

Because your worst map counts for 30% of each set, fixing weak maps beats polishing your best one.

Tie-breakers: eligible status, composite score, private final, worst private map, fewest crashes, fewest NFZ hits,

fewest invalid actions, lowest CPU time, team code.


Every map scores out of 1000 base points plus up to +60 uncapped early bonus. A crash or

timeout only zeroes that one map.

| Component | Max How it is scored |   |
| --- | --- | --- |
| Delivery value | 450 | Freshness-adjusted priority reward over total possible. Late grace- |
|   |   | window deliveries earn 50%. |
| On-time SLA | 250 Reward for orders delivered on or before deadline tick. |   |
| Energy efficiency | 175 Rewards useful work per unit of battery used, with no hard ceiling. |   |
| Fleet safety | 125 Drops by 20% per crash, 5% per NFZ hit, and 0.4% per invalid |   |
|   |   | action. 0 with no deliveries. |
| Early bonus | +60 | Extra credit for fast Critical (4×) and Urgent (2×) deliveries. |

## Example run

160 orders (20,000 total weighted): 56 delivered, 15,000 on-time, 2,000 late, efficiency 32, 1 crash, 1 NFZ hit, 5

invalid actions.

360.0

Value

187.5

87.5

91.25

+12.0

738.25

On-time

Efficiency

Safety

Early

Total pts


## The 4 Public Maps

Use these four maps locally to test different fleet mixes, storm detours, blackouts, and relays.

## Valley Ops

pub_01_valley_ops

Budget 1000 · Hubs 3 (3/3/3 pads)

Hazards 1 surging storm, 1 NFZ

Orders 145 total (36 perishable)

## Cold Chain Surge

pub_03_cold_chain_surge

Budget 1000 · Hubs 3 (2/2/1 pads)

Hazards 1 storm, 1 NFZ, 1 blackout, 1 recon

Orders 160 total (79 perishable, 6 hidden)

## Gale Corridor

pub_02_gale_corridor

Budget 1050 · Hubs 4 (3/3/2/2 pads)

Hazards 2 storms (1 surge), 2 NFZs, 1 recon

Orders 155 total (58 perishable, 6 hidden)

## Frontier Relay

pub_04_frontier_relay

Budget 1100 · Hubs 3 (3/2/2 pads)

Hazards 1 surge storm, 1 NFZ, 1 blackout, 1 recon Orders 145 total (31 perishable, 8 hidden)

7 hidden private maps (60%): Expect tighter budgets, heavier cargo, pad shortages, rotating

blackouts, hub-and-spoke relays, and larger recon zones (145–205 orders). Avoid hardcoding hub IDs or coordinates.


bar.

Presentation Mode (V) on Cold Chain Surge (tick 96), showing blackout hub H1, active NFZ-1, and the live score

## Compare two bots (A vs B)

Save a replay without launching the server:

py run.py --scenario pub_01_valley_ops --save-replay viewer/v1.json

Open Viewer, click … → Compare runs, and load v1.json into

Slot A and your new run into Slot B. Both maps scrub in sync with live score deltas.

## Keyboard shortcuts


## Your Explanatory Video

Your video is 30% of the Final Round. Judges score it out of 100% across four areas:

35%

Why you chose your fleet mix, routing, battery margins, and priority rules over alternatives.

3–5 min · 30%

## Strategy & trade-offs

30%

## Replay walkthrough

Real Viewer footage showing key decisions, storm or NFZ detours, relays, and outcomes.

20%

## Generalization & edge cases

How your controller holds up on unseen maps, tight budgets, blackouts, and hidden orders.

15%

Clear pacing, a short note on how you used AI tools, and candid weaknesses you noticed.

## Clarity & honest limitations

## Suggested 4-minute structure

Voice rule: Use your own voice or written captions. AI-generated voiceovers are not allowed. Press V

in the Viewer before recording to hide the side panels.


## Final Checklist

Verify & submit

## Hour 1

## Hours 2–4

## Final 30m

## Read & run

Test the starter bot and open

Viewer.

- Single UTF-8 file: Named <team_code>.py containing SkyFleetController.

Pre-check passes: py run.py --bot <team_code>.py --check --all exits clean.

- Within limits: 5s init CPU · 30s total CPU · 2s single-tick wall time.

- Sandbox clean: Allowed imports only, no open = [], no debug imports.

- Deterministic: Fixed seed in random.Random(seed) and explicit tie-breakers.

## Build & compare

Iterate draft, routing, hazards,

and replays.

## Freeze & record

Run checks, record video, and

upload.

Video ready: 3–5 minutes, own voice or captions (no AI voiceover), uploaded via the

official link.

## Good luck in the final round.

Keep a safe battery margin, react to hazard warnings before they go active, and

test across all four public maps so your bot handles unseen layouts well. See you on the leaderboard.
