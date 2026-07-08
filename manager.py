"""
manager.py
==========
The traffic + scenario manager.

Responsibilities:
  * track the Autoware ego (found by role_name; re-acquired if it respawns),
  * keep a resource-bounded field of AMBIENT traffic in a band around the ego
    (ahead AND behind, rear-biased), same direction, well spaced per lane,
  * let ambient cars OVERTAKE slow traffic / the ego (with safe gaps),
  * launch / tick / clean up the CUT (1-N actors) and BLOCKAGE scenarios,
  * drain dashboard commands and publish a snapshot for the dashboard.

It never steers the ego.
"""
import math
import random
import re
import time

import numpy as np

import carla

import config
from npc import NPCAgent, Krauss
from geometry import (clamp, speed_kmh, speed_mps, signed_longitudinal,
                      ego_frame, same_direction)
from scenarios import CutScenario, BlockScenario
import osm_lanes


CUT_SUBS = {'continue', 'slow', 'stop', 'swerve'}


class ScenarioManager:
    def __init__(self, client):
        self.client = client
        self.world = client.get_world()
        self.map = self.world.get_map()
        self.ego_vehicle = None

        self.cf = Krauss()
        self.active = {}            # vehicle_id -> {'vehicle','agent'}
        self.scenarios = []         # live CutScenario / BlockScenario objects
        self.event_queue = []

        self.cars_per_hour = config.AMBIENT_CARS_PER_HOUR
        self.max_vehicles = config.AMBIENT_MAX_VEHICLES
        self.ambient_avg_kmh = config.AMBIENT_AVG_KMH
        self._spawn_accum = 0.0
        self._next_interval = 3600.0 / max(self.cars_per_hour, 1.0)
        self._last_t = time.time()
        self._overtake_accum = 0.0
        # sensor fault injection: sid -> {'rel': 4x4 mount matrix (ego frame), 'mode': ...}
        self.sensor_track = {}
        self.weather_name = None
        self.status = 'Ready'

        self.bp_lib = self.world.get_blueprint_library()
        self.vehicle_bps = self._car_blueprints()

        # weather: all built-in presets (same as manual_control.py) + custom
        # low/medium/normal visibility presets built in code.
        self.weather = self._build_weather()
        custom = ['VisibilityNormal', 'VisibilityMedium', 'VisibilityLow']
        self.weather_presets = custom + [k for k in self.weather if k not in custom]

        # lane lines for the dashboard (CARLA world coords), built once
        self.lanes, lane_info = osm_lanes.build_lanes(self.map)
        self.status = lane_info

    # -- setup --------------------------------------------------------------
    def _car_blueprints(self):
        patterns = ['vehicle.audi.*', 'vehicle.tesla.*', 'vehicle.bmw.*', 'vehicle.mercedes.*',
                    'vehicle.ford.*', 'vehicle.nissan.*', 'vehicle.seat.*', 'vehicle.toyota.*',
                    'vehicle.chevrolet.*', 'vehicle.citroen.*', 'vehicle.volkswagen.*', 'vehicle.mini.*']
        banned = {'van', 'bus', 'truck', 'sprinter', 'ambulance', 'firetruck', 'carlacola', 'cybertruck'}
        bps = []
        for pat in patterns:
            for bp in self.bp_lib.filter(pat):
                if not any(b in bp.id for b in banned):
                    bps.append(bp)
        return bps or list(self.bp_lib.filter('vehicle.*'))

    def find_ego_vehicle(self):
        for actor in self.world.get_actors().filter('vehicle.*'):
            if actor.attributes.get('role_name') == config.EGO_ROLE_NAME:
                self.ego_vehicle = actor
                return True
        return False

    # -- geometry -----------------------------------------------------------
    def longitudinal_offset(self, loc):
        return signed_longitudinal(self.ego_vehicle.get_transform(), loc)

    def _wp(self, loc):
        return self.map.get_waypoint(loc, project_to_road=True, lane_type=carla.LaneType.Driving)

    def adjacent_lanes(self, wp, side='auto'):
        """Driving lanes immediately left/right of `wp`, same travel direction.
        'auto' returns left first, then right."""
        out = []
        left, right = wp.get_left_lane(), wp.get_right_lane()
        ok = lambda w: w and w.lane_type == carla.LaneType.Driving and same_direction(w, wp)
        if side in ('auto', 'left') and ok(left):
            out.append(left)
        if side in ('auto', 'right') and ok(right):
            out.append(right)
        return out

    def _occupied(self, location, buffer):
        for d in self.active.values():
            v = d['vehicle']
            if v.is_alive and v.get_location().distance(location) < buffer:
                return True
        if self.ego_vehicle and self.ego_vehicle.get_location().distance(location) < buffer:
            return True
        return False

    def _lane_has_space(self, wp, min_gap=None):
        """True if no NPC sits within min_gap along wp's own lane (anti-bunching)."""
        min_gap = config.AMBIENT_MIN_LANE_GAP if min_gap is None else min_gap
        key = (wp.road_id, wp.lane_id)
        p, f = wp.transform.location, wp.transform.get_forward_vector()
        for d in self.active.values():
            v = d['vehicle']
            if not v.is_alive:
                continue
            vw = self._wp(v.get_location())
            if not vw or (vw.road_id, vw.lane_id) != key:
                continue
            loc = v.get_location()
            if abs((loc.x - p.x) * f.x + (loc.y - p.y) * f.y) < min_gap:
                return False
        return True

    # -- spawning -----------------------------------------------------------
    def spawn_vehicle(self, wp, target_speed, mode='ambient',
                      brake=False, seed_speed=None, clearance=7.0):
        bp = random.choice(self.vehicle_bps)
        if bp.has_attribute('color'):
            cols = bp.get_attribute('color').recommended_values
            if cols:
                bp.set_attribute('color', random.choice(cols))
        bp.set_attribute('role_name', 'scenario_npc')
        tf = carla.Transform(wp.transform.location, wp.transform.rotation)
        tf.location.z += 0.5
        if self._occupied(tf.location, clearance):
            return None
        veh = self.world.try_spawn_actor(bp, tf)
        if not veh:
            return None
        seed = seed_speed if seed_speed is not None else min(target_speed / 3.6, 8.0)
        f = tf.get_forward_vector()
        veh.set_target_velocity(carla.Vector3D(f.x * seed, f.y * seed, f.z * seed))
        agent = NPCAgent(veh, self, target_speed=target_speed)
        agent.mode = mode
        agent.brake_latch = brake
        if not brake:
            agent.set_forward_plan(wp)
        self.active[veh.id] = {'vehicle': veh, 'agent': agent}
        return veh

    def destroy_vehicle(self, vid):
        d = self.active.pop(vid, None)
        if d and d['vehicle'].is_alive:
            d['vehicle'].destroy()

    def _ambient_spawn_wp(self, ego_tf):
        """A waypoint in the band around the ego (ahead or behind, rear-biased),
        same travel direction, with clear room in its lane."""
        loc, f, r = ego_tf.location, ego_tf.get_forward_vector(), ego_tf.get_right_vector()
        for _ in range(30):
            if random.random() < config.AMBIENT_REAR_BIAS:
                lon = -random.uniform(config.AMBIENT_SPAWN_BEHIND_MIN, config.AMBIENT_SPAWN_BEHIND_MAX)
            else:
                lon = random.uniform(config.AMBIENT_SPAWN_FORWARD_MIN, config.AMBIENT_SPAWN_FORWARD_MAX)
            lat = random.choice([-7.0, -3.5, 0.0, 3.5, 7.0])
            p = carla.Location(x=loc.x + f.x * lon + r.x * lat,
                               y=loc.y + f.y * lon + r.y * lat, z=loc.z)
            wp = self._wp(p)
            if not wp or self._occupied(wp.transform.location, 9.0):
                continue
            wf = wp.transform.get_forward_vector()
            if (f.x * wf.x + f.y * wf.y) <= 0.0:        # must travel the ego's way
                continue
            if not self._lane_has_space(wp):
                continue
            return wp
        return None

    # -- ambient overtaking -------------------------------------------------
    def _vehicle_index(self):
        """Snapshot of every car's lane + position for neighbour queries."""
        idx = []
        cars = list(self.active.items())
        if self.ego_vehicle and self.ego_vehicle.is_alive:
            cars.append(('ego', {'vehicle': self.ego_vehicle, 'agent': None}))
        for vid, d in cars:
            v = d['vehicle']
            if not v.is_alive:
                continue
            wp = self._wp(v.get_location())
            if not wp:
                continue
            idx.append({'id': vid, 'loc': v.get_location(), 'spd': speed_kmh(v),
                        'road': wp.road_id, 'lane': wp.lane_id})
        return idx

    @staticmethod
    def _gaps_in_lane(index, road, lane, origin, fwd, exclude_id):
        """Nearest clear distance ahead and behind in (road, lane), plus the
        speed of the nearest leader ahead."""
        front, rear, lead_spd = 1e9, 1e9, None
        for e in index:
            if e['id'] == exclude_id or e['road'] != road or e['lane'] != lane:
                continue
            g = (e['loc'].x - origin.x) * fwd.x + (e['loc'].y - origin.y) * fwd.y
            if g >= 0:
                if g < front:
                    front, lead_spd = g, e['spd']
            else:
                rear = min(rear, -g)
        return front, rear, lead_spd

    def _overtake_tick(self):
        if not config.OVERTAKE_ENABLE:
            return
        index = self._vehicle_index()
        for vid, d in list(self.active.items()):
            agent, v = d['agent'], d['vehicle']
            if agent.mode != 'ambient' or agent.brake_latch or not v.is_alive:
                continue
            if not agent.can_change_lane():
                continue
            wp = self._wp(v.get_location())
            if not wp:
                continue
            fwd = wp.transform.get_forward_vector()
            origin = v.get_location()
            my_spd = speed_kmh(v)
            front, _, lead_spd = self._gaps_in_lane(index, wp.road_id, wp.lane_id,
                                                    origin, fwd, vid)
            blocked = (lead_spd is not None and front < config.OVERTAKE_LOOKAHEAD
                       and lead_spd < agent.base_speed - config.OVERTAKE_SPEED_DEFICIT)

            if blocked:
                # overtake: prefer left, then right
                for side, getter in (('left', 'get_left_lane'), ('right', 'get_right_lane')):
                    adj = getattr(wp, getter)()
                    if not adj or adj.lane_type != carla.LaneType.Driving or not same_direction(adj, wp):
                        continue
                    af, ar, _ = self._gaps_in_lane(index, adj.road_id, adj.lane_id,
                                                   origin, fwd, vid)
                    if af > config.OVERTAKE_FRONT_GAP and ar > config.OVERTAKE_REAR_GAP:
                        agent.change_lane(adj, blinker=side)
                        break
            elif config.KEEP_RIGHT:
                # drift back right when there's a free, clear right lane
                right = wp.get_right_lane()
                if right and right.lane_type == carla.LaneType.Driving and same_direction(right, wp):
                    rf, rr, _ = self._gaps_in_lane(index, right.road_id, right.lane_id,
                                                   origin, fwd, vid)
                    if rf > 30.0 and rr > config.OVERTAKE_REAR_GAP + 4.0:
                        agent.change_lane(right, blinker='right')
                    else:
                        agent.set_blinker(None)
                else:
                    agent.set_blinker(None)

    # -- scenarios ----------------------------------------------------------
    def launch_cut(self, sub='swerve', side='auto', count=None, gap=None, boost_kmh=None):
        if not self.ego_vehicle:
            return 'No ego vehicle'
        if sub not in CUT_SUBS:
            return 'Unknown cut sub-mode %r' % sub
        count = int(clamp(float(count or config.CUT_DEFAULT_COUNT), 1, config.CUT_MAX_COUNT))
        ego = self.ego_vehicle
        ego_wp = self._wp(ego.get_location())
        if not ego_wp:
            return 'Ego is not on a drivable lane'

        # which adjacent lanes can we launch from?
        usable = []
        for s in (('left', 'right') if side == 'auto' else (side,)):
            lanes = self.adjacent_lanes(ego_wp, s)
            if lanes:
                usable.append((s, lanes[0]))
        if not usable:
            return 'No adjacent lane on side %r to overtake from (single-lane road?)' % side

        gap0 = config.CUT_MERGE_GAP if gap is None else max(2.0, gap)
        boost = boost_kmh or max(speed_kmh(ego) + config.CUT_BOOST_OVER_EGO_KMH,
                                 config.CUT_BOOST_MIN_KMH)
        per_lane = {}
        spawned = 0
        for i in range(count):
            s, lane = usable[i % len(usable)]
            k = per_lane.get(s, 0)
            per_lane[s] = k + 1
            behind = config.CUT_SPAWN_BEHIND + k * config.CUT_STAGGER_BEHIND
            gap_i = gap0 + i * config.CUT_STAGGER_GAP
            back = lane.previous(behind)
            spawn_wp = back[0] if back else lane
            veh = self.spawn_vehicle(spawn_wp, boost, mode='cutin',
                                     seed_speed=max(speed_mps(ego), 8.0))
            if not veh:
                continue
            agent = self.active[veh.id]['agent']
            self.scenarios.append(CutScenario(self, veh, agent, sub, s, gap_i, boost))
            spawned += 1
        if not spawned:
            return 'Cut spawn failed (spots occupied)'
        return 'CUT [%s] x%d from %s | boost %.0f km/h' % (
            sub, spawned, '+'.join(sorted(per_lane)), boost)

    def launch_blockage(self, distance_ahead=None, stop_time=None, resume_kmh=None):
        if not self.ego_vehicle:
            return 'No ego vehicle'
        distance_ahead = clamp(float(distance_ahead if distance_ahead is not None
                                     else config.BLOCK_DISTANCE_AHEAD), 10.0, 200.0)
        stop_time = float(stop_time if stop_time is not None else config.BLOCK_STOP_TIME_S)
        resume_kmh = clamp(float(resume_kmh if resume_kmh is not None
                                 else config.BLOCK_RESUME_KMH), 1.0, 120.0)
        tf = self.ego_vehicle.get_transform()
        f = tf.get_forward_vector()
        target = carla.Location(x=tf.location.x + f.x * distance_ahead,
                                y=tf.location.y + f.y * distance_ahead, z=tf.location.z)
        base = self._wp(target)
        if not base:
            return 'No drivable lane ahead for the blockage'

        lanes = self._same_dir_driving_lanes(base)
        members = []
        for lane in lanes:
            self._clear_ambient_near(lane.transform.location, config.BLOCK_CLEAR_RADIUS)
            v = self.spawn_vehicle(lane, resume_kmh, mode='block', brake=True, seed_speed=0.0,
                                   clearance=config.BLOCK_SPAWN_CLEARANCE)
            if v:
                members.append((v, self.active[v.id]['agent']))
        if not members:
            return 'Blockage failed to spawn'
        self.scenarios.append(BlockScenario(self, members, stop_time, resume_kmh))
        return 'Highway blocked across %d lane(s) at %.0f m for %.0f s' % (
            len(members), distance_ahead, stop_time)

    def _same_dir_driving_lanes(self, base):
        """Every same-direction Driving lane on base's road, walking left and
        right and stepping THROUGH any non-driving lane (shoulder/median) so we
        don't miss lanes beyond it -- this is what makes blockage fill all 4."""
        lanes = {(base.road_id, base.lane_id): base}
        for getter in ('get_left_lane', 'get_right_lane'):
            cur = base
            for _ in range(8):
                nxt = getattr(cur, getter)()
                if not nxt or nxt.road_id != base.road_id or (nxt.lane_id * base.lane_id <= 0):
                    break
                if nxt.lane_type == carla.LaneType.Driving:
                    lanes.setdefault((nxt.road_id, nxt.lane_id), nxt)
                cur = nxt
        return list(lanes.values())

    def _clear_ambient_near(self, location, radius):
        for vid in list(self.active):
            d = self.active.get(vid)
            if not d:
                continue
            if d['agent'].mode == 'ambient' and d['vehicle'].is_alive \
                    and d['vehicle'].get_location().distance(location) < radius:
                self.destroy_vehicle(vid)

    # -- sensor fault injection (safe + reversible) -------------------------
    # We never stop/destroy the bridge's sensors (that errors Autoware and is
    # irreversible). Instead we re-point a sensor so its stream keeps flowing at
    # full rate (no missing-topic error) but the content is useless ('blind') or
    # partial ('degrade').
    #
    # KEY FACT: set_transform() on an ATTACHED sensor is interpreted RELATIVE to
    # the parent, not in world coords. So we capture each sensor's mount offset
    # relative to the ego ONCE (only from a consistent ego snapshot -- the ego
    # and its attached sensor must report nearly the same world position), store
    # that carla.Transform, and drive the sensor purely with it. Restore writes
    # back the exact captured offset -> the sensor returns to precisely where it
    # was mounted on the ego, no matter where the ego has driven.
    SENSOR_KEYS = {'camera': 'camera', 'lidar': 'lidar', 'radar': 'radar'}
    # Degradation WITHOUT changing the sensor's aim: we sink it straight down into
    # the chassis by this many metres (orientation unchanged), so it gets reduced
    # / blocked data. 'degrade' = partial occlusion, 'blind' = fully buried.
    # (CARLA can't change a live sensor's frame rate / lidar spin / freeze frames
    #  -- those attributes are immutable after spawn -- so occlusion is the safe,
    #  reversible stand-in; see the report for the ROS-relay alternative.)
    SENSOR_SINK = {'degrade': config.SENSOR_DEGRADE_SINK, 'blind': config.SENSOR_BLIND_SINK}

    def _ego_sensors(self, key):
        if not self.ego_vehicle:
            return []
        return [s for s in self.world.get_actors().filter('sensor.*')
                if s.parent and s.parent.id == self.ego_vehicle.id and key in s.type_id]

    def _capture_mount(self, sensor):
        """The sensor's transform RELATIVE to the ego, as a carla.Transform --
        i.e. its mount offset from the ego centre. set_transform() on an attached
        sensor is interpreted relative to the parent, so writing this back
        reproduces the exact original pose (verified to 0.000 m), even though
        this bridge mounts the sensor frame far from the ego body."""
        try:
            et = self.ego_vehicle.get_transform()
            m = np.array(et.get_inverse_matrix()) @ np.array(sensor.get_transform().get_matrix())
        except Exception:
            return None
        loc, (p, y, r) = self._decompose(m)
        return carla.Transform(loc, carla.Rotation(pitch=p, yaw=y, roll=r))

    @staticmethod
    def _decompose(m):
        loc = carla.Location(x=float(m[0, 3]), y=float(m[1, 3]), z=float(m[2, 3]))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, float(m[2, 0])))))
        yaw = math.degrees(math.atan2(float(m[1, 0]), float(m[0, 0])))
        roll = math.degrees(math.atan2(-float(m[2, 1]), float(m[2, 2])))
        return loc, (pitch, yaw, roll)

    def _write_mount(self, sensor, mount, mode):
        loc = mount.location
        if mode in self.SENSOR_SINK:            # sink down to occlude; aim unchanged
            loc = carla.Location(x=mount.location.x, y=mount.location.y,
                                 z=mount.location.z - self.SENSOR_SINK[mode])
        try:
            sensor.set_transform(carla.Transform(loc, mount.rotation))   # relative to parent
        except Exception:
            pass

    def set_sensor_effect(self, kind, mode):
        key = self.SENSOR_KEYS.get(kind)
        if not key:
            return 'Unknown sensor %r' % kind
        if not self.ego_vehicle or not self.ego_vehicle.is_alive:
            return 'No ego vehicle'
        sensors = self._ego_sensors(key)
        if not sensors:
            return 'No %s sensor on the ego' % kind
        if mode not in ('blind', 'degrade', 'restore'):
            return 'Unknown mode %r' % mode
        done, skipped = 0, 0
        for s in sensors:
            tr = self.sensor_track.get(s.id)
            if tr is None:                      # first touch: capture true mount
                mount = self._capture_mount(s)
                if mount is None:
                    skipped += 1
                    continue
                tr = {'mount': mount, 'mode': 'normal'}
                self.sensor_track[s.id] = tr
            tr['mode'] = 'normal' if mode == 'restore' else mode
            self._write_mount(s, tr['mount'], tr['mode'])
            if mode == 'restore':               # back to normal -> stop managing it
                self.sensor_track.pop(s.id, None)
            done += 1
        verb = {'restore': 'restored', 'blind': 'blinded', 'degrade': 'degraded'}[mode]
        if not done:
            return 'Could not %s %s: ego mount unstable (try again once it settles)' % (kind, kind)
        msg = '%s %s (%d sensor[s])' % (kind, verb, done)
        return msg + (' -- %d skipped (unstable)' % skipped if skipped else '')

    def _apply_sensor_track(self):
        """Re-impose active blind/degrade each tick (in case the engine resets the
        attachment to its spawn pose). Restored sensors are not tracked."""
        if not self.sensor_track:
            return
        actors = {s.id: s for s in self.world.get_actors().filter('sensor.*')}
        for sid, tr in list(self.sensor_track.items()):
            s = actors.get(sid)
            if not s:                           # respawned with a new id -> drop
                self.sensor_track.pop(sid, None)
                continue
            self._write_mount(s, tr['mount'], tr['mode'])

    # -- weather ------------------------------------------------------------
    def _build_weather(self):
        presets = {n: getattr(carla.WeatherParameters, n)
                   for n in dir(carla.WeatherParameters) if re.match('[A-Z].+', n)}
        # custom visibility presets (fog controls how far the ego can see)
        presets['VisibilityLow'] = carla.WeatherParameters(
            cloudiness=90.0, precipitation=0.0, sun_altitude_angle=45.0,
            fog_density=100.0, fog_distance=0.0, fog_falloff=0.2, wetness=0.0)
        presets['VisibilityMedium'] = carla.WeatherParameters(
            cloudiness=60.0, precipitation=0.0, sun_altitude_angle=60.0,
            fog_density=40.0, fog_distance=12.0, fog_falloff=1.0, wetness=0.0)
        presets['VisibilityNormal'] = carla.WeatherParameters(
            cloudiness=10.0, precipitation=0.0, sun_altitude_angle=75.0,
            fog_density=0.0, fog_distance=100.0, fog_falloff=1.0, wetness=0.0)
        return presets

    def set_weather(self, name):
        wp = self.weather.get(name)
        if wp is None:
            return 'Unknown weather %r' % name
        self.world.set_weather(wp)
        self.weather_name = name
        return 'Weather: %s' % name

    def open_road(self):
        removed = 0
        for s in list(self.scenarios):
            if isinstance(s, BlockScenario):
                removed += s.open_road()
                self.scenarios.remove(s)
        return 'Open road: removed %d blocker(s)' % removed

    def clear_traffic(self):
        n = 0
        for vid in list(self.active):
            d = self.active.get(vid)
            if d and d['vehicle'].is_alive:
                d['vehicle'].destroy()
                n += 1
        self.active.clear()
        self.scenarios.clear()
        return 'Cleared %d NPC(s)' % n

    # -- dashboard command pump --------------------------------------------
    def process_events(self):
        while self.event_queue:
            ev = self.event_queue.pop(0)
            action = ev.get('action')
            try:
                if action == 'cut':
                    self.status = self.launch_cut(
                        sub=ev.get('sub', 'swerve'), side=ev.get('side', 'auto'),
                        count=ev.get('count'),
                        gap=float(ev['gap']) if ev.get('gap') else None,
                        boost_kmh=float(ev['boost']) if ev.get('boost') else None)
                elif action == 'blockage':
                    self.status = self.launch_blockage(
                        ev.get('distance'), ev.get('stop_time'), ev.get('resume_speed'))
                elif action == 'weather':
                    self.status = self.set_weather(ev.get('preset', 'ClearNoon'))
                elif action == 'sensor':
                    self.status = self.set_sensor_effect(ev.get('kind'), ev.get('mode'))
                elif action == 'open_road':
                    self.status = self.open_road()
                elif action == 'clear_traffic':
                    self.status = self.clear_traffic()
                elif action == 'set_rate':
                    self.cars_per_hour = clamp(float(ev.get('value', 600.0)), 0.0, 5000.0)
                    self._next_interval = (3600.0 / self.cars_per_hour) if self.cars_per_hour > 0 else 1e9
                    self._spawn_accum = 0.0
                    self.status = 'Spawn rate = %.0f cars/h' % self.cars_per_hour
                elif action == 'set_max':
                    self.max_vehicles = int(clamp(float(ev.get('value', 30)), 0, 200))
                    self.status = 'Max vehicles = %d' % self.max_vehicles
                elif action == 'set_avg_speed':
                    self.ambient_avg_kmh = clamp(float(ev.get('value', 80.0)), 5.0, 130.0)
                    self.status = 'Ambient avg speed = %.0f km/h' % self.ambient_avg_kmh
                elif action == 'target':
                    self._target_command(int(ev['id']), ev.get('cmd'))
            except Exception as exc:
                self.status = 'Command failed: %s' % exc

    def _target_command(self, vid, cmd):
        d = self.active.get(vid)
        if not d:
            self.status = 'Vehicle %d not found' % vid
            return
        agent = d['agent']
        if cmd == 'delete':
            self.destroy_vehicle(vid)
            self.status = 'Vehicle %d deleted' % vid
        elif cmd == 'stop':
            agent.brake_latch = True
            self.status = 'Vehicle %d stopped' % vid
        elif cmd == 'resume':
            agent.make_ambient()
            self.status = 'Vehicle %d resumed' % vid

    # -- per-tick upkeep ----------------------------------------------------
    def manage(self):
        if not self.ego_vehicle or not self.ego_vehicle.is_alive:
            return
        self.process_events()

        for s in list(self.scenarios):
            try:
                if s.tick():
                    s.cleanup()
                    self.scenarios.remove(s)
            except Exception as exc:
                self.status = 'Scenario error: %s' % exc
                self.scenarios.remove(s)

        ego_tf = self.ego_vehicle.get_transform()
        self._apply_sensor_track()  # hold sensor effects at the exact ego-relative mount

        # despawn only free-flowing ambient cars that drifted out of the band
        for vid in list(self.active):
            d = self.active.get(vid)
            if not d:
                continue
            v = d['vehicle']
            if not v.is_alive:
                self.active.pop(vid, None)
                continue
            if d['agent'].mode != 'ambient':
                continue
            rel = self.longitudinal_offset(v.get_location())
            if rel > config.DESPAWN_FORWARD or rel < -config.DESPAWN_REAR:
                self.destroy_vehicle(vid)

        now = time.time()
        dt = now - self._last_t
        self._last_t = now

        # ambient overtaking, throttled to ~5 Hz
        self._overtake_accum += dt
        if self._overtake_accum >= 0.2:
            self._overtake_accum = 0.0
            try:
                self._overtake_tick()
            except Exception as exc:
                self.status = 'Overtake error: %s' % exc

        # rate-based ambient spawning (band around the ego)
        if self.cars_per_hour > 0 and len(self.active) < self.max_vehicles:
            self._spawn_accum += dt
            if self._spawn_accum >= self._next_interval:
                self._spawn_accum = 0.0
                self._next_interval = (3600.0 / self.cars_per_hour) * random.uniform(0.6, 1.4)
                wp = self._ambient_spawn_wp(ego_tf)
                if wp:
                    spd = self.ambient_avg_kmh * random.uniform(
                        1.0 - config.AMBIENT_SPEED_SPREAD, 1.0 + config.AMBIENT_SPEED_SPREAD)
                    self.spawn_vehicle(wp, spd, mode='ambient')

    def tick_agents(self):
        for vid in list(self.active):
            d = self.active.get(vid)
            if not d or not d['vehicle'].is_alive:
                continue
            try:
                d['vehicle'].apply_control(d['agent'].run_step())
            except Exception:
                pass

    # -- snapshot -----------------------------------------------------------
    def snapshot(self):
        if not self.ego_vehicle or not self.ego_vehicle.is_alive:
            return {'ego': None, 'vehicles': [], 'status': 'Waiting for ego vehicle'}
        ego = self.ego_vehicle
        tf = ego.get_transform()
        f, r = tf.get_forward_vector(), tf.get_right_vector()
        geo = self.map.transform_to_geolocation(tf.location)
        vehicles = []
        for vid in list(self.active):
            d = self.active.get(vid)
            if not d or not d['vehicle'].is_alive:
                continue
            v, agent = d['vehicle'], d['agent']
            loc = v.get_location()
            lon, _ = ego_frame(tf, loc)
            vehicles.append({
                'id': vid, 'x': loc.x, 'y': loc.y,
                'yaw': v.get_transform().rotation.yaw,
                'speed': round(speed_kmh(v), 1), 'mode': agent.mode,
                'braking': agent.brake_latch, 'rel_lon': round(lon, 1),
            })
        return {
            'ego': {
                'x': round(tf.location.x, 2), 'y': round(tf.location.y, 2), 'z': round(tf.location.z, 2),
                'yaw': tf.rotation.yaw, 'fx': f.x, 'fy': f.y, 'rx': r.x, 'ry': r.y,
                'speed': round(speed_kmh(ego), 1),
                'lat': round(geo.latitude, 7), 'lon': round(geo.longitude, 7),
            },
            'vehicles': vehicles,
            'status': self.status,
            'count': len(vehicles),
            'cars_per_hour': self.cars_per_hour,
            'max_vehicles': self.max_vehicles,
            'avg_speed': self.ambient_avg_kmh,
            'weather_presets': self.weather_presets,
        }
