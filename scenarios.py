"""
scenarios.py
============
The two major scenarios, as self-contained state machines the manager ticks.

CUT  (realistic, shared approach for every sub-mode)
    1. spawn the actor ~CUT_SPAWN_BEHIND m BEHIND the ego, in an adjacent lane
       (same direction),
    2. accelerate and OVERTAKE the ego,
    3. once its nose is CUT_MERGE_GAP m ahead, MERGE into the ego's lane,
    4. then run the chosen sub-behaviour:
         'continue' -> hold the ego's speed ahead, then dissolve into traffic
         'slow'     -> drop to CUT_SLOW_KMH in front of the ego
         'stop'     -> brake to a full stop in front of the ego (brake-check)
         'swerve'   -> hold briefly, then swerve back out and accelerate away
    The ego's live position is read every tick, so the manoeuvre tracks wherever
    the ego currently is.

BLOCKAGE
    A stopped car in EVERY same-direction lane, BLOCK_DISTANCE_AHEAD m ahead of
    the ego -- the road is fully blocked. Auto-releases after BLOCK_STOP_TIME_S
    (or immediately on "Open road").

Each scenario exposes:  tick() -> True when finished;  cleanup().
"""
import time

import carla

import config
from geometry import (clamp, speed_kmh, speed_mps, signed_longitudinal,
                      on_same_lane)


class CutScenario:
    def __init__(self, manager, vehicle, agent, sub, side, gap, boost):
        self.m = manager
        self.veh = vehicle
        self.agent = agent
        self.sub = sub                 # 'continue' | 'slow' | 'stop' | 'swerve'
        self.side = side
        self.gap = gap
        self.boost = boost
        self.stage = 'chase'
        self.t0 = 0.0
        self.swerved = False
        agent.mode = 'cutin'
        agent.ignore_safety = True
        agent.target_speed = boost

    def _ego_wp(self):
        ego = self.m.ego_vehicle
        if not ego or not ego.is_alive:
            return None, None
        wp = self.m.map.get_waypoint(ego.get_location(), project_to_road=True,
                                     lane_type=carla.LaneType.Driving)
        return ego, wp

    def tick(self):
        ego, ego_wp = self._ego_wp()
        if ego is None or ego_wp is None or not self.veh.is_alive:
            return True
        my_wp = self.m.map.get_waypoint(self.veh.get_location(), project_to_road=True,
                                        lane_type=carla.LaneType.Driving)
        if my_wp is None:
            return False
        rel = signed_longitudinal(ego.get_transform(), self.veh.get_location())
        on_ego_lane = on_same_lane(my_wp, ego_wp)
        now = time.time()

        if self.stage == 'chase':
            # accelerate in the adjacent lane until our nose is `gap` ahead
            self.agent.ignore_safety = True
            self.agent.target_speed = self.boost
            if rel >= self.gap:
                # build the merge path ONCE (smooth curve into the ego's lane)
                self.agent.change_lane(ego_wp, blinker='right' if self.side == 'left' else 'left')
                self.stage = 'merge'

        elif self.stage == 'merge':
            self.agent.target_speed = self.boost
            if on_ego_lane:
                self.agent.set_blinker(None)
                self.stage = self.sub
                self.t0 = now

        elif self.stage == 'continue':
            self.agent.ignore_safety = False
            self.agent.target_speed = clamp(speed_kmh(ego), 10.0, self.agent.base_speed)
            if now - self.t0 > config.CUT_KEEP_HOLD_S:
                return True

        elif self.stage == 'slow':
            self.agent.ignore_safety = False
            self.agent.target_speed = config.CUT_SLOW_KMH
            if now - self.t0 > config.CUT_SLOW_HOLD_S:
                return True

        elif self.stage == 'stop':
            self.agent.brake_latch = True
            if now - self.t0 > config.CUT_STOP_HOLD_S:
                return True

        elif self.stage == 'swerve':
            if now - self.t0 < config.CUT_SWERVE_HOLD_S:
                self.agent.ignore_safety = False
                self.agent.target_speed = clamp(speed_kmh(ego), 10.0, self.agent.base_speed)
            else:
                # swerve back out into an adjacent lane and bolt away (built once)
                if not self.swerved:
                    lanes = self.m.adjacent_lanes(ego_wp, self.side)
                    if lanes:
                        self.agent.ignore_safety = True
                        self.agent.change_lane(lanes[0], blinker=self.side)
                    self.swerved = True
                self.agent.target_speed = self.boost
                if not on_ego_lane:
                    return True
        return False

    def cleanup(self):
        if self.veh.is_alive:
            self.agent.make_ambient()


class BlockScenario:
    def __init__(self, manager, vehicle_agents, stop_time, resume_kmh):
        self.m = manager
        self.members = vehicle_agents          # list of (vehicle, agent)
        self.release_t = time.time() + stop_time if stop_time > 0 else None
        self.resume_kmh = resume_kmh
        self.released = False
        for _, agent in self.members:
            agent.mode = 'block'
            agent.brake_latch = True

    def open_road(self):
        """Hard-remove every blocker immediately."""
        n = 0
        for veh, _ in self.members:
            if veh.is_alive:
                self.m.destroy_vehicle(veh.id)
                n += 1
        self.members = []
        return n

    def tick(self):
        self.members = [(v, a) for v, a in self.members if v.is_alive]
        if not self.members:
            return True
        if not self.released and self.release_t is not None and time.time() >= self.release_t:
            self.released = True
            for _, agent in self.members:
                agent.brake_latch = False
                agent.target_speed = min(self.resume_kmh, self.m.ambient_avg_kmh)
                agent.resume_forward()
        # once released, the blockers rejoin ambient traffic and despawn normally
        if self.released:
            for _, agent in self.members:
                agent.mode = 'ambient'
            return True
        return False

    def cleanup(self):
        for _, agent in self.members:
            if agent._veh.is_alive:
                agent.make_ambient()
