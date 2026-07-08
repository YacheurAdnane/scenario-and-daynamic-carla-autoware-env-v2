"""
config.py
=========
All tunables for the scenario_v2 traffic + scenario controller, in one place.

The ego is ALWAYS driven by Autoware. This program never steers the ego -- it
only builds traffic and on-demand scenarios *around* the ego and watches how it
reacts.
"""

# --- connection -------------------------------------------------------------
CARLA_HOST = 'localhost'
CARLA_PORT = 2000
CARLA_TIMEOUT = 15.0

EGO_ROLE_NAME = 'ego_vehicle'      # Autoware spawns the ego with this role_name

# --- control loop -----------------------------------------------------------
DT = 0.05                          # sim/control period (s) -> 20 Hz

# --- dashboard --------------------------------------------------------------
DASH_HOST = '0.0.0.0'
DASH_PORT = 5000

# ===========================================================================
# Ambient traffic
# ===========================================================================
# Cars are kept inside a band around the ego: up to AMBIENT_SPAWN_FORWARD_MAX
# ahead and AMBIENT_SPAWN_BEHIND_MAX behind, all travelling the ego's direction.
# Most cars are seeded BEHIND (REAR_BIAS) so you watch traffic come up and pass.
AMBIENT_SPAWN_FORWARD_MIN = 25.0    # nearest a car spawns ahead of ego (m)
AMBIENT_SPAWN_FORWARD_MAX = 100.0   # farthest ahead (m)
AMBIENT_SPAWN_BEHIND_MIN = 20.0     # nearest a car spawns behind ego (m)
AMBIENT_SPAWN_BEHIND_MAX = 100.0    # farthest behind (m)
AMBIENT_REAR_BIAS = 0.7             # P(spawn behind) vs ahead  (0..1, higher = more rear)

DESPAWN_FORWARD = 160.0             # destroy once a car drifts this far ahead (m)
DESPAWN_REAR = 150.0                # ... or this far behind (m)

AMBIENT_AVG_KMH = 80.0              # mean ambient cruise speed
AMBIENT_SPEED_SPREAD = 0.18         # each car: avg * uniform(1-spread, 1+spread)
AMBIENT_MAX_VEHICLES = 30
AMBIENT_CARS_PER_HOUR = 600.0       # spawn rate (vehicles/hour entering the scene)

# realism: don't pack a lane -- a new car needs this much clear road, in its own
# lane, ahead AND behind the chosen spot, or the spawn is skipped.
AMBIENT_MIN_LANE_GAP = 18.0         # (m)

ROUTE_LENGTH_M = 1000.0             # forward lane-follow route built per car
ROUTE_STEP_M = 10.0

# ===========================================================================
# Ambient overtaking (so cars route around a slow ego / slow traffic)
# ===========================================================================
OVERTAKE_ENABLE = True
OVERTAKE_SPEED_DEFICIT = 12.0       # leader must be this much slower (km/h) to trigger
OVERTAKE_LOOKAHEAD = 38.0           # only react to a leader within this distance (m)
OVERTAKE_FRONT_GAP = 12.0           # target lane needs this clear ahead (m)
OVERTAKE_REAR_GAP = 10.0            # ... and this clear behind, + a speed margin (m)
LANE_CHANGE_COOLDOWN = 4.0          # min seconds between a car's lane changes
KEEP_RIGHT = False                  # drift back right after passing (off = change only when blocked)
LANE_CHANGE_MIN_AHEAD = 22.0        # a lane change is aimed at least this far ahead (smoothness)
LANE_CHANGE_TIME = 1.8             # ... or this many seconds ahead at current speed

# ===========================================================================
# CUT scenario
# ===========================================================================
# Realistic approach shared by every cut sub-mode: the actor spawns far behind
# the ego in an ADJACENT lane, accelerates, overtakes the ego, then merges into
# the ego's lane a short gap ahead -- and only then does its sub-behaviour.
CUT_SPAWN_BEHIND = 100.0            # actor spawns this far behind the ego (m)
CUT_MERGE_GAP = 7.0                 # nose this far ahead of ego before merging (m)
CUT_BOOST_OVER_EGO_KMH = 30.0       # approach speed = ego speed + this (km/h)
CUT_BOOST_MIN_KMH = 60.0            # ... but never slower than this
CUT_DEFAULT_COUNT = 1              # cars per launch (overridable from the dashboard)
CUT_MAX_COUNT = 4
CUT_STAGGER_BEHIND = 22.0           # extra spacing between multiple cut actors (m)
CUT_STAGGER_GAP = 8.0               # extra merge-gap per extra actor (column spacing, m)

CUT_KEEP_HOLD_S = 6.0               # 'continue' : hold ahead this long, then dissolve
CUT_SLOW_KMH = 25.0                # 'slow'     : reduce to this speed after merging
CUT_SLOW_HOLD_S = 7.0
CUT_STOP_HOLD_S = 6.0               # 'stop'     : full stop this long, then drive off
CUT_SWERVE_HOLD_S = 1.5            # 'swerve'   : hold ahead, then swerve back out

# ===========================================================================
# BLOCKAGE scenario
# ===========================================================================
# A stopped car in EVERY same-direction lane some distance ahead -> the road is
# fully blocked, nowhere for the ego to go, until released ("Open road").
BLOCK_DISTANCE_AHEAD = 100.0        # default blockage distance ahead of ego (m)
BLOCK_STOP_TIME_S = 15.0            # auto-release after this long (0 = manual only)
BLOCK_RESUME_KMH = 18.0            # speed blockers pull away at once released
BLOCK_CLEAR_RADIUS = 9.0           # remove ambient cars this close to a blocker spot (m)
BLOCK_SPAWN_CLEARANCE = 2.5        # blockers in adjacent lanes sit ~3.2 m apart, so the
                                   # spawn "is this spot free" check must be < that gap

# ===========================================================================
# Sensor fault injection
# ===========================================================================
# Degrade/blind sink the ego sensor straight down into the chassis (aim
# unchanged) so it gets reduced / blocked data. CARLA can't change a live
# sensor's frame rate or lidar spin, so occlusion is the safe, reversible
# stand-in (see the report for the ROS-relay alternative for true rate faults).
SENSOR_DEGRADE_SINK = 1.2          # 'degrade': partial occlusion, metres down
SENSOR_BLIND_SINK = 6.0            # 'blind'  : fully buried -> no useful data

# ===========================================================================
# Lane rendering / map source
# ===========================================================================
# 'carla' : draw real lane boundaries straight from CARLA's map (solid edges,
#           dashed dividers, from CARLA's own lane markings). Same coordinate
#           frame as the cars -> always perfectly aligned, no calibration.
#           (default -- the OSM overlay was ~3 m off.)
# 'osm'   : draw lane lines from the Autoware lanelet2 map, auto-aligned to
#           CARLA. Only needed if you specifically want the Autoware geometry.
LANE_SOURCE = 'carla'
CARLA_LANE_STEP = 4.0               # sampling along each lane for the boundary lines (m)

# OSM map path. Leave None to AUTO-DISCOVER the map Autoware is currently running
# (read from its `map_path:=` launch arg), so switching maps just works. Set an
# explicit path to override.
OSM_MAP_PATH = None
AUTOWARE_MAP_FALLBACK = '/home/yacheur/autoware_map/try_fix_it/lanelet2_map.osm'

# OSM -> CARLA transform. Leave None to auto-fit at startup (Y-flip + centroid
# alignment of the two road point clouds). If the overlay is slightly off, set
# it explicitly: (flip_y, dx, dy, yaw_deg).
LANE_TRANSFORM = None
LANE_FIT_WAYPOINT_STEP = 4.0        # CARLA waypoint sampling for the auto-fit (m)
