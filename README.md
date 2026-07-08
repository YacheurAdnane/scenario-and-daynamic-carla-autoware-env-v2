# scenario_v2 — Autoware ego traffic & scenario controller

A clean rebuild of the traffic + scenario tool. The **ego is always driven by
Autoware**; this program never steers it. It builds realistic traffic and two
on-demand scenarios *around* the ego and watches how the ego reacts, with a live
dashboard that draws the **real lane lines** from your Autoware map.

```
python3 main.py          # then open http://localhost:5000
```

Prereqs: CARLA on `localhost:2000`, and Autoware + the CARLA bridge running so
the ego exists with `role_name == 'ego_vehicle'`.

---

## What it does

### Ambient traffic — band around the ego, rear-biased, self-spacing, overtaking
Ambient cars spawn in a band **around** the ego — up to `AMBIENT_SPAWN_FORWARD_MAX`
ahead and `AMBIENT_SPAWN_BEHIND_MAX` behind (default 100 m each), all travelling
the **ego's direction**. `AMBIENT_REAR_BIAS` (default 0.7) keeps **most cars
behind** so you watch them come up and pass. A new car is only placed if its lane
has `AMBIENT_MIN_LANE_GAP` clear (anti-bunching — no stacking in one lane). Cars
despawn once they drift past `DESPAWN_FORWARD/REAR`.

**Overtaking (only when actually blocked):** a car stuck behind a slower leader
(incl. the ego) looks for a free adjacent lane — checks a safe front + rear gap,
signals, and changes lane to pass. It does **not** change lanes without reason
(`KEEP_RIGHT` is off by default; flip it on if you want highway keep-right
discipline). This is why traffic no longer piles up at ~20 km/h behind a slow
ego — verified live: cars reach up to ~100 km/h and route around the jam. Lane
changes are **smoothed**: a softer lateral PID (`K_P` 1.0 vs CARLA's 1.95),
capped steering, and a target aimed well ahead in the new lane
(`LANE_CHANGE_MIN_AHEAD` / `LANE_CHANGE_TIME`) so the path curves over distance
instead of snapping sideways into the barrier. All routing uses the CARLA map,
so cars stay on real lanes and never U-turn.

### Scenario 1 — CUT (realistic, 4 sub-modes)
Every sub-mode shares the same realistic approach:

1. an actor spawns **~100 m behind** the ego in an **adjacent lane**,
2. **accelerates and overtakes** the ego,
3. once its nose is `merge gap` (default 7 m) ahead, **merges into the ego's
   lane**,
4. then runs the chosen behaviour:

| Sub-mode | After merging |
|---|---|
| **swerve** (fishtail) | holds briefly, then swerves back out and bolts away |
| **stop** | brakes to a full stop in front of the ego (brake-check) |
| **slow** | drops to `CUT_SLOW_KMH` (25 km/h) in front of the ego |
| **continue** | holds the ego's speed ahead, then dissolves into traffic |

The ego's **live position is read every tick**, so the manoeuvre always tracks
wherever the ego currently is. Needs a multi-lane road (something to overtake
from); on a single-lane road it reports that and does nothing.

**Multiple cuts at once:** set *Number of cars* (1–`CUT_MAX_COUNT`, default 4).
Actors are spread across the available adjacent lanes and staggered behind /
ahead (`CUT_STAGGER_BEHIND`, `CUT_STAGGER_GAP`) so they come up and cut in one
after another and stack into a column ahead of the ego, instead of spawning on
top of each other.

### Scenario 2 — BLOCKAGE
Spawns a **stopped car in every same-direction lane** at a chosen distance ahead
(default 100 m) — the road is fully blocked, nowhere for the ego to go. The lane
scan walks left and right and **steps through any non-driving lane** (shoulder /
median), so on a 4-lane road it fills **all 4** instead of stopping at the first
gap. Any ambient car sitting on a blocker spot is cleared first. Auto-releases
after `stop time` (cars pull away and rejoin traffic), or remove them instantly
with **Open road**.

### Weather
All built-in CARLA presets (the same list `manual_control.py` exposes — ClearNoon,
HardRainNoon, WetCloudySunset, ClearNight, …) **plus three code-built visibility
presets**: `VisibilityLow` (dense fog, ~0 m), `VisibilityMedium`, `VisibilityNormal`
— shown first in the dropdown (`world.set_weather`). Verified live: changes apply
and persist (the bridge does not override them). Besides looks, **fog / rain /
night physically degrade the camera and lidar** in CARLA, so this also doubles as
a *safe* sensor-degradation test — Autoware just gets harder data, never a
missing-stream error.

### Sensor fault injection (safe, reversible, exact restore)
Per sensor type (**camera / lidar / radar**): **degrade**, **blind**, or
**restore**. It **occludes** the ego's sensor — sinks it down into the chassis
with its **aim unchanged** (`SENSOR_DEGRADE_SINK` / `SENSOR_BLIND_SINK`) — instead
of stopping/destroying it. The stream keeps flowing at full rate, so Autoware sees
reduced/blocked-but-valid data (no missing-topic error, no crash).

How restore is exact: `set_transform()` on an *attached* sensor is interpreted
**relative to the parent**, and on this bridge the sensor frame is mounted ~800 m
from the ego body. So on first touch we capture each sensor's **offset from the
ego centre** (`ego⁻¹ · sensor`) and drive it purely with that — degrade/blind keep
the offset and only sink Z, restore writes the offset straight back. Verified
live: location error after restore = **0.000 m**.

> Why occlusion and not "lower the frame rate / slow the lidar spin"? CARLA
> sensor attributes (`rotation_frequency`, frame rate, resolution) are **immutable
> after spawn**, and the bridge's stream can't be intercepted externally — so true
> rate/freeze faults need a ROS relay node (see `REPORT.md` §9). Occlusion is the
> safe, reversible in-process stand-in.

> Why re-point and not `stop()`/`destroy()`? Tested live: `sensor.stop()` from an
> external CARLA client only unsubscribes *our* client — the bridge keeps
> streaming to Autoware, so it has no effect. `destroy()` *would* cut the stream
> but is irreversible and makes Autoware error/lose the sensor — exactly what you
> asked to avoid. (This map's ego has 6 cameras + 1 lidar + gnss + imu and **no
> radar**, so the radar buttons report "no radar sensor" until a map provides one.)

### Dashboard
Top-down, ego-centred (ego at centre, heading up). Draws the **real lane lines**
— solid road edges, dashed lane dividers — under live ego + NPC markers, ego
telemetry (x/y/z, speed, heading, GNSS), the scenario controls, and per-NPC
stop / go / delete.

---

## Lane lines — from CARLA, aligned by construction (default)

`LANE_SOURCE = 'carla'`: lane boundaries are built from CARLA's own map topology
(`get_topology` + lane markings) — solid road edges, dashed dividers — in the
**same coordinate frame as the ego and the cars**, so they line up exactly:
nothing to calibrate, no transform, no drift as the ego moves. This is why you
don't need probe / "MPC" markers ahead and behind the ego to re-align the map
each frame — the ego pose is CARLA ground truth and the lanes are already in
that frame. Verified live: nearest lane line to the ego centre ≈ 1.7 m (= half a
lane). 1268 boundary polylines on your `A10` map.

**Why not the Autoware OSM?** Still supported (`LANE_SOURCE = 'osm'`, map
auto-discovered from Autoware's live `map_path:=` arg via
`osm_lanes.discover_map_path()`), but its `local_x/local_y` frame fits CARLA with
a **~3 m residual** on `A10` (measured) — that was the "wrong position" you saw.
CARLA-native lanes avoid it entirely. If you still want the Autoware geometry,
set `LANE_SOURCE='osm'` and optionally pin alignment with
`LANE_TRANSFORM = (flip_y, dx, dy, yaw_deg)`.

> Either way, NPC spawning/routing always uses the CARLA map, so traffic
> behaviour is independent of the lane overlay.

---

## Files

| File | Role |
|---|---|
| `main.py` | entry point: connect, wait for ego, run the loop, serve the dashboard |
| `config.py` | every tunable (connection, traffic, both scenarios, lane source) |
| `manager.py` | ego tracking, ambient traffic, scenario launch/tick, snapshot |
| `npc.py` | `NPCAgent` (lane-follow + Krauss car-following + TTC brake) and `Krauss` |
| `scenarios.py` | `CutScenario` (4 sub-modes) and `BlockScenario` state machines |
| `osm_lanes.py` | lanelet2 OSM → lane lines, OSM→CARLA auto-fit, CARLA fallback |
| `geometry.py` | small shared helpers |
| `dashboard.py` | Flask app + HTML/canvas dashboard |

*(`npc.py` is deliberately not called `agents.py` — that would shadow CARLA's
own `agents` package.)*

---

## Tuning cheat-sheet (`config.py`)

| Goal | Change |
|---|---|
| Actor starts further back / closer | `CUT_SPAWN_BEHIND` |
| Tighter / looser cut-in | `CUT_MERGE_GAP` |
| Faster / slower overtake | `CUT_BOOST_OVER_EGO_KMH`, `CUT_BOOST_MIN_KMH` |
| Max cars per cut launch | `CUT_MAX_COUNT`, spacing `CUT_STAGGER_BEHIND/GAP` |
| Brake-check duration | `CUT_STOP_HOLD_S` |
| Reduced-speed value | `CUT_SLOW_KMH` |
| Blockage distance / hold | `BLOCK_DISTANCE_AHEAD`, `BLOCK_STOP_TIME_S` |
| Denser / faster ambient traffic | `AMBIENT_CARS_PER_HOUR`, `AMBIENT_AVG_KMH`, `AMBIENT_MAX_VEHICLES` |
| Band size ahead / behind ego | `AMBIENT_SPAWN_FORWARD_MAX`, `AMBIENT_SPAWN_BEHIND_MAX` |
| More cars behind vs ahead | `AMBIENT_REAR_BIAS` (0..1) |
| Less / more lane bunching | `AMBIENT_MIN_LANE_GAP` |
| Eager / cautious overtaking | `OVERTAKE_SPEED_DEFICIT`, `OVERTAKE_FRONT_GAP`, `OVERTAKE_REAR_GAP` |
| Turn overtaking / keep-right off | `OVERTAKE_ENABLE`, `KEEP_RIGHT` |
| Force / nudge the map | `OSM_MAP_PATH`, `LANE_TRANSFORM`, `LANE_SOURCE` |

## Extra realism touches added (beyond the 6 fixes)

* **Turn signals** — ambient cars and cut actors blink before every lane change
  (`set_light_state`), cleared when done.
* **Anti-bunching spawn** — a lane must have `AMBIENT_MIN_LANE_GAP` clear ahead
  and behind before a car is placed there, so traffic looks spread out.
* **Smoothed lane changes** — softer lateral PID + capped steering + look-ahead
  targets, so cars (and the fishtail) don't fling into the barrier.
* **Keep-right discipline** — optional (`KEEP_RIGHT`, off by default): return to a
  free right lane after overtaking.
* **Driver speed spread** — each car cruises at avg × `uniform(±SPREAD)` so they
  naturally form gaps and overtakes, not a uniform train.
* **Staggered multi-cut** — multiple cut actors line up into a column ahead
  rather than spawning on top of each other.

Tell me if you want more — e.g. tailgaters, random hard-brakers in ambient
traffic, an emergency-vehicle pass, or a merge-from-on-ramp scenario.

---

## Status / testing note

Tested live against your running CARLA 0.9.15 + Autoware on the `A10` map:
* lanes = CARLA-native, 1268 polylines, aligned (≈1.7 m to ego centre);
* **blockage fills all 4 lanes** (4/4 blockers spawned);
* **cut launches N actors** (verified x3);
* ambient cars reach **up to ~100 km/h** and **overtake** a stopped ego.

Run `python3 main.py`, open the dashboard, and drive the scenarios. Watching a
live overtake/fishtail is the only thing I can't see from here — if any car still
clips the barrier on a sharp curve, raise `LANE_CHANGE_MIN_AHEAD` or lower the
lateral `K_P` in `npc.py`.
