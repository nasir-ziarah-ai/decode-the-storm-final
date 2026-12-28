# Video outline — Decode the Storm final round

Target length 4:00 (limit 3–5 min). Your own voice or captions; no AI voiceover.
Press `V` in the Viewer before recording to hide the side panels.

Every number below comes from the current `bot.py` and the replays saved in `viewer/`.

## Numbers to quote

| Map | Starter bot | Our bot | Delivered | Crashes / NFZ hits / invalid |
|---|---|---|---|---|
| Valley Ops | 200.9 | 687.8 | 98 / 145 | 0 / 0 / 0 |
| Gale Corridor | 176.9 | 653.8 | 104 / 155 | 0 / 0 / 0 |
| Cold Chain Surge | 215.9 | 670.0 | 112 / 160 | 0 / 0 / 0 |
| Frontier Relay | 100.2 | 580.6 | 68 / 145 | 0 / 0 / 0 |
| **Public final (0.7·avg + 0.3·min)** | **151.5** | **627.8** | | |

- The starter crashed 8–10 drones on every map, which zeroed its 125 safety points.
- CPU: about 0.2–0.3 s per map against the 30 s limit; 100% deterministic in the official check.
- Stress testing: 216 extra maps we generated ourselves from the public four (76 mixed maps plus seven stress families of 20 seeds each: heavy cargo, blackouts, relays, low budget, weather, recon, and all combined). Zero crashes, zero NFZ hits, zero invalid actions on all 216.

## 0:00–1:00 Approach (rubric: strategy and trade-offs, 35%)

Say what the problem really is: too many orders, so the job is choosing, and a crash costs 20% of safety plus the drone.

1. **Fleet: scout-leaning mix, 5 Scouts / 4 Runners / 1 Heavy on a 1000 budget.**
   - Why: 80–90% of the value is Critical and Urgent orders with 21–29 tick deadlines, so speed matters more than payload.
   - Trade-off we measured: a second Heavy did not help. Fleets with zero, one or two Heavies scored within a few points of each other on 68 maps, and two Heavies was the lowest. We keep one as insurance for heavy-cargo maps.
   - The draft scales with the budget (no Heavy under 800 credits) and never uses hub IDs or coordinates.
2. **Trip choice: value minus a price for time.**
   - Each docked drone scores every 1–3 order batch in every visiting order: on-time value, late value (32%), perishable decay, early bonus, minus a per-tick price for flight, recharge and expected waiting at the landing hub.
   - **A drone may say no.** If the best trip is worth less than waiting about 20 ticks for a typical order, the drone stays docked and available. This one rule added 12 points on average across 68 maps, mainly by not stranding drones at a blacked-out hub.
3. **Battery: simulate before you fly.**
   - Before loading, the bot flies the whole tour in a forward simulation using predicted storm positions, the wind forecast and no-fly timings.
   - In the air it re-simulates the way home when the margin is thin, and turns back if it would not make it.
   - Trade-off: a 16% planning margin costs a few deliveries, but looser margins (4–10%) brought crashes back in our sweeps and scored lower.

## 1:00–2:30 Live replay (rubric: replay walkthrough, 30%)

Suggested clips, with the tick to scrub to.

**Clip A — Compare Mode, Valley Ops (about 20 s).**
Load `viewer/starter_01.json` in Slot A and `viewer/final_01.json` in Slot B. Scrub to the end: 200.9 vs 687.8, 9 crashes vs 0.

**Clip B — Relay with a same-tick handoff, Frontier Relay, `viewer/final_04.json` (about 30 s).**
- Tick 12: Scout D04 loads one order for a relay haul to hub H3 (`relay1_H3`).
- Tick 24: D04 unloads at H3 and Scout D05 loads the same order (O007) in the same tick. This works because D04 acts before D05 in fleet order.
- Tick 29: D05, flying that delivery, passes recon zone R1 and its sensor reveals 8 hidden orders.
- Explain why relays exist here: 79 of the 145 orders spawn at the two west hubs but drop near the central hub H3, about 600 units away, which is at the edge of a Scout's battery.

**Clip C — Batching the revealed orders, same replay (about 15 s).**
- Tick 30 and tick 35: Scouts D04 and D03 each load two Critical orders in one trip (`load2_CRIT`).
- Point to make: hidden orders count against you whether you scan or not, and they arrive clustered.

**Clip D — No-fly zone detour, Cold Chain Surge, `viewer/final_03.json` (about 20 s).**
- Ticks 65–68: NFZ-1 goes live at tick 65. Runner D06 passes 16–29 units outside its edge on the way to a drop and then home.
- Point to make: zones are treated as obstacles from their warning, so zero NFZ hits on every map.

**Clip E — Blackout handling, Frontier Relay, `viewer/final_04.json` (about 20 s).**
- Hub H3 is blacked out from tick 110 to 150. At tick 150 only three drones are docked there.
- Point to make: trips that would land a low-battery drone at the dead hub are priced for the wait and mostly declined.

Turn labels on with `L` so the debug labels (`drop_`, `to_`, `recon_`, `trunk_`, `relay_drop`, `rtb_low`) are visible.

## 2:30–3:30 Generalization and edge cases (rubric: 20%)

- **Nothing is hardcoded.** Fleet, hubs, hazards and demand are all read from `config` and `state` each run.
- **We tested on maps we had never tuned on.** 216 generated maps, including budgets of 450–950, one charging pad per hub, blackouts rotating across every hub, winds 1.5× stronger, and no-fly zones placed on top of hubs.
- **What those maps taught us (each was a real crash we fixed):**
  - A hub inside a no-fly zone: dock at a point of the hub's dock ring that lies outside the zone, or evacuate before it goes live.
  - Two hazards with no gap between them: treat them as one obstacle and commit to one side.
  - Storm sitting on a hub: enter from the nearest edge, and count the 2.4× drain.
  - Storm in a map corner: do not try to leave through the map edge.
  - Strong headwind inside a storm: ground speed can fall below 4 units per tick, so the estimate uses storm speed minus wind.
  - Two hubs 33 units apart: never issue a zero-length move, which still burns battery.
  - End of game with the hub out of reach: hover until the last tick instead of flying to a crash.
- **Last line of defence:** if `decide()` ever raised an exception, a fallback sends every drone to its nearest hub instead of scoring zero on the map.

## 3:30–4:00 Limits and AI use (rubric: clarity and honesty, 15%)

Honest weaknesses:

- **Heavy cargo is mostly left behind.** Orders over 7.5 kg are 20–27% of the value on three public maps and we deliver only a small part of them. Adding Heavies did not pay for itself in testing.
- **Frontier Relay is still our weakest map (580.6).** Long hauls sit at the edge of battery range, so fewer orders are delivered there than anywhere else (68 of 145).
- **Scouts sit idle 20–40% of the time** once light orders run out. Sending them to other hubs scored lower in testing, so we left it out.
- **Relays and handoffs are rare.** They are implemented and verified, but add only a point or two on average.
- **Batches are rare for Scouts** because two orders seldom fit in 4 kg.
- **Unknowns:** wind is only forecast 20 ticks ahead and surges 10 ticks ahead, so long trips rely on the in-flight check.

AI use (say it plainly): the controller was written with an AI coding agent (Claude Code). We directed the priorities, and decisions were made from measured runs on the public and generated maps, not from guesses. State who on the team did what.

## Script (read aloud or use as captions; about 3 min 50 s)

**Scene 1 — Title and problem (0:00–0:25).** Screen: stock viewer, Valley Ops at tick 0.
"This is our Decode the Storm controller, team DD-2026-BAEDAEFF. Every map has more orders than any fleet can deliver, so the real job is choosing which orders to fly, and never losing a drone, because one crash costs a fifth of the safety score."

**Scene 2 — Fleet and trip choice (0:25–1:00).** Screen: fleet panel, then a few ticks of play.
"We draft a scout-leaning fleet: on a thousand credits, five Scouts, four Runners and one Heavy. Eighty to ninety percent of the value is Critical and Urgent orders with deadlines around twenty-five ticks, so speed beats payload. We tested a second Heavy on heavy-cargo maps: it gained fifteen points there, lost a little everywhere else and crashed twice in storms, so we kept one. Each docked drone scores every batch of up to three orders as delivered value minus a price for the time it takes, and it may decline a trip that is worth less than waiting."

**Scene 3 — Starter versus ours (1:00–1:20).** Screen: Compare Mode, `starter_01.json` and `final_01.json`, scrub to the end.
"On Valley Ops the starter bot crashes nine drones and scores 201. Ours finishes with zero crashes and 688. Across the four public maps we go from 151 to 628."

**Scene 4 — Relay, handoff and recon (1:20–1:55).** Screen: `final_04.json`, ticks 12 to 35, labels on.
"Frontier Relay is a hub-and-spoke map: most orders start in the west but drop near the central hub. At tick 12 a Scout hauls an order to the central hub. At tick 24 it unloads, and a second Scout loads the same order in the same tick, because the engine runs drones in fleet order. Five ticks later that Scout passes the recon zone and reveals eight hidden orders, and two Scouts each take two of them in one trip."

**Scene 5 — Hazards (1:55–2:25).** Screen: `final_03.json`, ticks 60 to 70, then `final_04.json` around tick 150.
"No-fly zones are treated as obstacles from the moment they are announced. Here a Runner passes about twenty units outside a live zone. We predict each storm's path forty-five ticks ahead and count the extra battery when a storm covers a hub. During this hub's blackout only three drones are waiting there, because a trip that would land a low-battery drone at a dead hub is priced for the wait."

**Scene 6 — Battery safety (2:25–2:50).** Screen: any delivery flight, labels on.
"Before a drone loads, we fly its whole tour in a forward simulation with predicted storms, wind and zone timings. In the air it re-checks the way home, and turns back if the margin is gone. That is why we have zero crashes, zero no-fly hits and zero invalid actions on every map we tested."

**Scene 7 — Unseen maps (2:50–3:20).** Screen: the results table from this file, or the viewer paused.
"We cannot see the private maps, so we generated our own from the public four: 216 extra maps with tight budgets, single charging pads, rotating blackouts, heavy cargo, hub-and-spoke layouts, extra storms and hidden orders. Those maps found real bugs, such as a hub inside a no-fly zone and a storm in a map corner, and we fixed each one. Nothing in the code refers to a hub name or a coordinate."

**Scene 8 — Limits and AI use (3:20–3:50).** Screen: Frontier Relay final frame.
"Our weaknesses: heavy cargo is mostly left behind, long-haul maps like this one are our lowest at 581, and Scouts sit idle once light orders run out. We wrote the controller with an AI coding agent, Claude Code; we set the priorities and every decision came from measured runs. [Say who on the team did what.]"

## Recording checklist

- [ ] Open the viewer in a full-size browser window: `http://localhost:8765/index.html?replay=final_01.json` (or `cinematic.html` for the graded look).
- [ ] Wait until the header shows `bot / <map name>` and the timeline ends at 239. If it says "Sample Baseline", reload the page.
- [ ] Press `L` for labels and `V` for presentation mode before each take.
- [ ] Record the scenes in order; use Compare Mode only for Scene 3.
- [ ] If you use the cinematic look, show the stock look once (press `G`) and say the grade is only a visual filter.
- [ ] Use your own voice or captions. No AI voiceover.
- [ ] Check the final length is between 3 and 5 minutes.
- [ ] Upload the video and `DD-2026-BAEDAEFF.py` through the official link.

## Optional: cinematic grade for the footage

`viewer/cinematic.html` is the stock viewer plus a cosmetic colour grade (golden-hour light, soft bloom, ACES tone curve, vignette, film grain). It changes no data, scores, labels or playback.

- Open it the same way: `http://localhost:8765/cinematic.html?replay=final_04.json`
- It opens in a clean-map mode: orders still waiting for pickup are drawn as small markers, orders being flown keep the full beacon and tether, and the sector grid is hidden. `C` switches back to full detail.
- The default colour look is "command center" (cool navy and cyan); `K` switches to the warmer golden-hour look and back.
- `G` switches between the grade and the stock look; `T` adds a tilt-shift blur at the map edges (use it only for shots where nothing at the edges needs to be read).
- Record in a full-size browser window (the map is about twice as large as in a narrow side pane) and press `V` to hide the side panels.
- The rubric asks for real Viewer footage, so show the stock look at least once (press `G`) and say in one line that the grade is only a visual filter. The stock `index.html` is untouched.

## Before you submit

1. The submission file is `DD-2026-BAEDAEFF.py` (an exact copy of `bot.py`); the official check passes on it.
2. To re-run the check: `/opt/homebrew/bin/python3.14 run.py --bot DD-2026-BAEDAEFF.py --check --all`.
3. Upload `DD-2026-BAEDAEFF.py` and the video through the official link.
