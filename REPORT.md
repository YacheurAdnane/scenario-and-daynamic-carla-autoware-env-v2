# scenario_v2 — Technical Report

**Component:** Traffic & scenario controller for an Autoware-driven CARLA ego vehicle
**Platform:** CARLA 0.9.15, Python 3.10, map `A10`
**Date:** 2026-06-22

---

## 1. Purpose & scope

`scenario_v2` builds a realistic, controllable traffic environment *around* an
ego vehicle that is driven by **Autoware** (via the CARLA–Autoware bridge), and
injects on-demand test scenarios so the ego's behaviour can be observed and
evaluated. **It never steers the ego** — it only reads the ego's pose and
populates / perturbs the world around it.

It provides, from a single web dashboard (`http://localhost:5000`):

1. **Ambient traffic** — realistic background cars around the ego, with
   car-following, overtaking and lane discipline.
2. **CUT scenario** — one or more cars that come from behind, overtake, cut into
   the ego's lane and then stop / slow / continue / swerve.
3. **BLOCKAGE scenario** — a stopped car in every lane ahead, fully blocking the
   road, then released.
4. **Weather control** — every CARLA preset plus custom low/medium/normal
   visibility presets.
5. **Sensor fault injection** — safe, reversible degrade / blind / restore of the
   ego's camera, lidar and radar.
6. **Live lane-line map** — real lane geometry drawn under the cars.

---

## 2. How to run

```bash
# 1. CARLA running on localhost:2000
# 2. Autoware + the CARLA bridge running (ego spawns with role_name 'ego_vehicle')
cd ~/simulation/scenario_v2
python3 main.py
# open http://localhost:5000
```

Dependencies: `carla` (0.9.15), `flask`, `numpy` — all present in the environment.

---

## 3. Code structure — what each file does

| File | Responsibility |
|---|---|
| **`main.py`** | Entry point. Connects to CARLA, waits for the Autoware ego, then runs the 20 Hz loop (`manage()` + `tick_agents()`) and serves the dashboard in a background thread. |
| **`config.py`** | **Every tunable parameter**, grouped by feature. The only file you normally edit. Full reference in §10. |
| **`manager.py`** | The core `ScenarioManager`: tracks the ego, runs ambient traffic (spawn/despawn/overtake), launches and ticks the CUT & BLOCKAGE scenarios, handles weather and sensor effects, and builds the dashboard snapshot. |
| **`npc.py`** | `NPCAgent` (one per car) — lane-following on top of CARLA's `BasicAgent`, Krauss car-following, TTC emergency braking, smooth lane changes, turn signals. Plus the `Krauss` safe-speed model. |
| **`scenarios.py`** | The two scenario state machines: `CutScenario` (4 sub-modes) and `BlockScenario`. |
| **`geometry.py`** | Small shared helpers (speed, longitudinal/lateral projection into the ego frame, lane-direction tests). |
| **`osm_lanes.py`** | Builds the dashboard lane lines — from CARLA's native map topology (default) or from the Autoware lanelet2 OSM (auto-discovered + auto-aligned). |
| **`dashboard.py`** | Flask app + the single-page HTML/canvas dashboard (top-down ego-centred map + all controls). |

*(`npc.py` is deliberately **not** named `agents.py` — that would shadow CARLA's
own `agents` package.)*

### Control flow (per 20 Hz tick)
```
main loop ──► manager.manage()
                ├─ process_events()            # drain dashboard commands
                ├─ tick each live scenario      # cut / blockage state machines
                ├─ _apply_sensor_track()        # hold any sensor fault
                ├─ despawn ambient cars out of band
                ├─ _overtake_tick() (5 Hz)      # ambient lane-change decisions
                └─ spawn new ambient car (rate-based)
            ──► manager.tick_agents()           # NPCAgent.run_step() -> apply_control
```

---

## 4. Ambient traffic

- **Where cars spawn:** in a band around the ego — up to `AMBIENT_SPAWN_FORWARD_MAX`
  ahead and `AMBIENT_SPAWN_BEHIND_MAX` behind, always travelling the ego's
  direction. `AMBIENT_REAR_BIAS` biases most cars to the rear so you watch them
  come up and pass.
- **Anti-bunching:** a car is only placed if its lane is clear by
  `AMBIENT_MIN_LANE_GAP` ahead and behind — no stacking in one lane.
- **Despawn:** cars are removed once they drift past `DESPAWN_FORWARD` /
  `DESPAWN_REAR`.
- **Following:** each car uses the **Krauss** safe-speed model (keeps a safe gap
  from the leader) and a **TTC emergency brake** (full brake if time-to-collision
  < 1.8 s or gap < 5 m).
- **Overtaking (`_overtake_tick`):** if a car is blocked by a leader slower than
  its cruise speed by `OVERTAKE_SPEED_DEFICIT` within `OVERTAKE_LOOKAHEAD`, and an
  adjacent same-direction lane has a safe front (`OVERTAKE_FRONT_GAP`) and rear
  (`OVERTAKE_REAR_GAP`) gap, it signals and changes lane. It **only** changes when
  blocked (no reasonless changes); optional keep-right via `KEEP_RIGHT`.
- **Smooth lane changes:** softer lateral PID than CARLA's default and a target
  aimed well ahead (`LANE_CHANGE_MIN_AHEAD` / `LANE_CHANGE_TIME`), so the path
  curves over distance instead of snapping sideways.

*All NPC routing uses the CARLA map (`get_waypoint`, `get_left_lane/right_lane`),
so cars stay on real lanes and never U-turn.*

---

## 5. CUT scenario (4 sub-modes)

Every sub-mode shares the same **realistic approach**, tracking the ego's live
position each tick:

1. the actor spawns `CUT_SPAWN_BEHIND` m **behind** the ego in an **adjacent
   lane**,
2. accelerates (`CUT_BOOST_*`) and **overtakes** the ego,
3. once its nose is `CUT_MERGE_GAP` m ahead, **merges** into the ego's lane,
4. then runs the chosen behaviour:

| Sub-mode | After merging |
|---|---|
| `swerve` | holds briefly (`CUT_SWERVE_HOLD_S`), then swerves back out and accelerates away |
| `stop` | full brake in front of the ego for `CUT_STOP_HOLD_S`, then drives off |
| `slow` | drops to `CUT_SLOW_KMH` for `CUT_SLOW_HOLD_S` |
| `continue` | holds the ego's speed for `CUT_KEEP_HOLD_S`, then dissolves into traffic |

**Multiple cars per launch:** *Number of cars* (1…`CUT_MAX_COUNT`). Actors are
spread across the available adjacent lanes and staggered
(`CUT_STAGGER_BEHIND` / `CUT_STAGGER_GAP`) so they cut in one after another into a
column, not on top of each other. Needs a multi-lane road; on a single-lane road
it reports that and does nothing.

---

## 6. BLOCKAGE scenario

A **stopped car in every same-direction lane** at `BLOCK_DISTANCE_AHEAD` m ahead —
the road is fully blocked. The lane scan walks left and right and **steps through
non-driving lanes** (shoulder/median), so a 4-lane road is fully filled. Ambient
cars on a blocker spot are cleared first (`BLOCK_CLEAR_RADIUS`). Auto-releases
after `BLOCK_STOP_TIME_S` (blockers pull away at `BLOCK_RESUME_KMH` and rejoin
traffic) or instantly via **Open road**.

> Fix note: adjacent blockers sit ~3.2 m apart, so the spawn "is this spot free"
> check uses `BLOCK_SPAWN_CLEARANCE` (2.5 m) instead of the default 7 m — that is
> what previously caused only every-other lane to fill.

---

## 7. Lane-line map

Default `LANE_SOURCE='carla'`: lane boundaries are built from CARLA's own map
topology and lane markings (solid edges, dashed dividers), in the **same
coordinate frame as the cars** → aligned by construction, no calibration
(verified: nearest lane line to ego centre ≈ 1.7 m = half a lane). The Autoware
lanelet2 OSM is still available (`LANE_SOURCE='osm'`, map auto-discovered from
Autoware's live `map_path:=`), but fits CARLA with a ~3 m residual, so CARLA-native
is the default.

---

## 8. Weather

All built-in CARLA presets (same list as `manual_control.py`) **plus three
code-built visibility presets** shown first in the dropdown:

| Preset | Effect |
|---|---|
| `VisibilityLow` | dense fog (`fog_density=100, fog_distance=0`) — very low visibility |
| `VisibilityMedium` | moderate fog (`fog_density=40, fog_distance=12`) |
| `VisibilityNormal` | clear (`fog_density=0, fog_distance=100`) |

`world.set_weather()` is applied and persists. Fog/rain/night also **physically
degrade the camera and lidar** in CARLA, so weather doubles as a *safe* sensor
stress test (Autoware just gets harder data, never a missing stream).

---

## 9. Sensor fault injection (camera / lidar / radar)

Per sensor type: **degrade**, **blind**, **restore**.

**Mechanism (and why this one):**
- `sensor.stop()` from an external CARLA client only unsubscribes *our* client —
  the bridge keeps streaming to Autoware, so it has **no effect** (verified live).
- `sensor.destroy()` *would* cut the stream but is **irreversible** and makes
  Autoware lose/raise an error on the sensor — disallowed by the "don't break
  Autoware" requirement.
- A live sensor's **frame rate, lidar spin (`rotation_frequency`), point rate and
  resolution are immutable after spawn** in CARLA — they cannot be reduced at
  runtime from any client.

So degrade/blind work by **occlusion**: we capture each sensor's mount **offset
relative to the ego centre** once (`ego⁻¹·sensor`, exact to 0.000 m — note this
bridge mounts the sensor frame ~800 m from the ego body, which the relative
capture absorbs), then **sink the sensor straight down into the chassis**
(`SENSOR_DEGRADE_SINK` / `SENSOR_BLIND_SINK`) with its **aim unchanged**. The
stream keeps flowing at full rate (no missing-topic error → no Autoware crash),
but the data is reduced/blocked. **Restore** writes the captured offset straight
back — pixel-exact return to the original mount.

> `set_transform()` on an attached sensor is interpreted **relative to the
> parent**; this is the basis of both the exact restore and the aim-preserving
> occlusion.

**Limitation & the proper alternative.** Occlusion is a safe *stand-in* for the
overheating-style faults (freeze frames, lower frame rate, slower lidar spin). A
faithful version of those must be done **at the ROS layer** — a small relay node
that subscribes to the sensor topics and republishes them dropped / delayed /
decimated. That is reversible and Autoware-safe but lives in the ROS graph, not
in this external CARLA client. *This can be added if the sensor topic names are
provided.* On this map the ego has 6 cameras + 1 lidar + gnss + imu and **no
radar**, so the radar buttons report "no radar sensor" until a map provides one.

---

## 10. Full parameter reference (`config.py`)

### Connection & loop
| Parameter | Default | Meaning |
|---|---|---|
| `CARLA_HOST` / `CARLA_PORT` | localhost / 2000 | CARLA RPC endpoint |
| `CARLA_TIMEOUT` | 15.0 | client timeout (s) |
| `EGO_ROLE_NAME` | `ego_vehicle` | role_name Autoware gives the ego |
| `DT` | 0.05 | control period (s) → 20 Hz |
| `DASH_HOST` / `DASH_PORT` | 0.0.0.0 / 5000 | dashboard bind address |

### Ambient traffic
| Parameter | Default | Meaning |
|---|---|---|
| `AMBIENT_SPAWN_FORWARD_MIN/MAX` | 25 / 100 | nearest/farthest a car spawns **ahead** of ego (m) |
| `AMBIENT_SPAWN_BEHIND_MIN/MAX` | 20 / 100 | nearest/farthest a car spawns **behind** ego (m) |
| `AMBIENT_REAR_BIAS` | 0.7 | probability a new car spawns behind vs ahead (0–1) |
| `DESPAWN_FORWARD / DESPAWN_REAR` | 160 / 150 | despawn once a car drifts this far ahead / behind (m) |
| `AMBIENT_AVG_KMH` | 80 | mean cruise speed (also live-settable on the dashboard) |
| `AMBIENT_SPEED_SPREAD` | 0.18 | per-car speed = avg × uniform(1±spread) |
| `AMBIENT_MAX_VEHICLES` | 30 | cap on simultaneous ambient cars |
| `AMBIENT_CARS_PER_HOUR` | 600 | spawn rate (vehicles/hour) |
| `AMBIENT_MIN_LANE_GAP` | 18 | required clear road in-lane before spawning (anti-bunching, m) |
| `ROUTE_LENGTH_M / ROUTE_STEP_M` | 1000 / 10 | length / resolution of each car's forward route |

### Overtaking & lane changes
| Parameter | Default | Meaning |
|---|---|---|
| `OVERTAKE_ENABLE` | True | master switch for ambient overtaking |
| `OVERTAKE_SPEED_DEFICIT` | 12 | leader must be this much slower (km/h) to trigger an overtake |
| `OVERTAKE_LOOKAHEAD` | 38 | only react to a leader within this distance (m) |
| `OVERTAKE_FRONT_GAP` | 12 | required clear distance ahead in the target lane (m) |
| `OVERTAKE_REAR_GAP` | 10 | required clear distance behind in the target lane (m) |
| `LANE_CHANGE_COOLDOWN` | 4.0 | min seconds between a car's lane changes |
| `KEEP_RIGHT` | False | return to a free right lane after passing (off = change only when blocked) |
| `LANE_CHANGE_MIN_AHEAD` | 22 | a lane change is aimed at least this far ahead (smoothness, m) |
| `LANE_CHANGE_TIME` | 1.8 | …or this many seconds ahead at current speed |

### CUT scenario
| Parameter | Default | Meaning |
|---|---|---|
| `CUT_SPAWN_BEHIND` | 100 | actor spawns this far behind the ego (m) |
| `CUT_MERGE_GAP` | 7 | nose this far ahead of ego before merging in (m) |
| `CUT_BOOST_OVER_EGO_KMH` | 30 | approach speed = ego speed + this (km/h) |
| `CUT_BOOST_MIN_KMH` | 60 | …but never slower than this |
| `CUT_DEFAULT_COUNT` | 1 | default cars per launch |
| `CUT_MAX_COUNT` | 4 | max cars per launch |
| `CUT_STAGGER_BEHIND` | 22 | extra spacing between multiple actors (m) |
| `CUT_STAGGER_GAP` | 8 | extra merge-gap per extra actor (column spacing, m) |
| `CUT_KEEP_HOLD_S` | 6 | `continue`: hold ahead this long, then dissolve |
| `CUT_SLOW_KMH` | 25 | `slow`: speed after merging (km/h) |
| `CUT_SLOW_HOLD_S` | 7 | `slow`: hold duration |
| `CUT_STOP_HOLD_S` | 6 | `stop`: full-stop duration, then drive off |
| `CUT_SWERVE_HOLD_S` | 1.5 | `swerve`: hold ahead before swerving back out |

### BLOCKAGE scenario
| Parameter | Default | Meaning |
|---|---|---|
| `BLOCK_DISTANCE_AHEAD` | 100 | distance ahead of ego to place the block (m) |
| `BLOCK_STOP_TIME_S` | 15 | auto-release after this long (0 = manual only) |
| `BLOCK_RESUME_KMH` | 18 | speed blockers pull away at once released |
| `BLOCK_CLEAR_RADIUS` | 9 | remove ambient cars this close to a blocker spot (m) |
| `BLOCK_SPAWN_CLEARANCE` | 2.5 | spot-free check radius for blockers (< 3.2 m lane spacing) |

### Sensor fault injection
| Parameter | Default | Meaning |
|---|---|---|
| `SENSOR_DEGRADE_SINK` | 1.2 | `degrade`: metres to sink the sensor into the chassis (partial occlusion) |
| `SENSOR_BLIND_SINK` | 6.0 | `blind`: metres to sink (fully buried → no useful data) |

### Lane rendering / map source
| Parameter | Default | Meaning |
|---|---|---|
| `LANE_SOURCE` | `'carla'` | `'carla'` = native lane boundaries (aligned); `'osm'` = Autoware lanelet2 overlay |
| `CARLA_LANE_STEP` | 4.0 | sampling along each lane for boundary lines (m) |
| `OSM_MAP_PATH` | None | force a specific OSM file; None = auto-discover from Autoware |
| `AUTOWARE_MAP_FALLBACK` | …/try_fix_it/… | OSM used if no running Autoware is found |
| `LANE_TRANSFORM` | None | manual OSM→CARLA transform `(flip_y, dx, dy, yaw_deg)`; None = auto-fit |
| `LANE_FIT_WAYPOINT_STEP` | 4.0 | CARLA waypoint sampling for the OSM auto-fit (m) |

---

## 11. Validation (tested live on CARLA + Autoware, map `A10`)

| Feature | Result |
|---|---|
| Lane overlay | CARLA-native, 1268 polylines, ≈1.7 m to ego centre (aligned) |
| Blockage | fills **all 4 lanes** (4/4 blockers) |
| Cut (multi) | launches N actors (verified ×3) |
| Ambient speed/overtake | cars reach ~100 km/h and overtake a stopped ego |
| Map auto-discovery | picks Autoware's live `map_path` map |
| Weather | 26 presets, `VisibilityLow` → fog 100, applies & persists |
| Sensor restore | exact, **0.000 m** location error; aim preserved during degrade/blind |

---

## 12. Known limitations

- **The ego is Autoware-controlled**; this tool never steers it. Ego speed/route
  is whatever Autoware does.
- **True sensor rate/spin/freeze faults** need a ROS relay node (see §9);
  occlusion is the safe in-process stand-in.
- **Bridge quirk:** on this setup the ego's sensor frame is mounted ~800 m from
  the ego body, and the ego actor occasionally flickers during (re)spawn. The
  tool is robust to both (relative sensor capture; ego re-acquired each tick), but
  it's worth noting for anyone reading raw CARLA actor transforms.
- **CUT** needs a multi-lane road to have a lane to overtake from.
