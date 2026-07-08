"""
npc.py
======
The per-NPC controller.

(Named npc.py, NOT agents.py, on purpose: CARLA ships its own top-level
`agents` package -- a local module called agents.py would shadow it.)

Every ambient car and every scenario actor is an NPCAgent built on CARLA's
BasicAgent. It follows its lane forward (no U-turns), keeps a safe Krauss
car-following gap, and brakes for time-to-collision. Scenario state machines
(see scenarios.py) steer an actor by setting a handful of public fields each
tick -- they never touch CARLA controls directly:

    agent.target_speed   desired cruise speed (km/h)
    agent.brake_latch    True -> full brake, overrides everything
    agent.ignore_safety  True -> drop car-following (used mid cut-in)
    agent.change_lane(wp)/set_forward_plan(wp)/resume_forward()
"""
import os
import sys
import time

import carla

# --- locate CARLA's PythonAPI "agents" package ------------------------------
_AGENT_CANDIDATES = [
    '/home/yacheur/carla/PythonAPI/carla',
    os.path.expanduser('~/carla/PythonAPI/carla'),
    '/opt/carla/PythonAPI/carla',
]
for _p in _AGENT_CANDIDATES:
    if os.path.isdir(os.path.join(_p, 'agents')):
        if _p not in sys.path:
            sys.path.append(_p)
        break

from agents.navigation.basic_agent import BasicAgent       # noqa: E402
from agents.navigation.local_planner import RoadOption      # noqa: E402

import config                                               # noqa: E402
from geometry import clamp, speed_mps                        # noqa: E402


class Krauss:
    """Krauss safe-speed car-following (longitudinal)."""
    def __init__(self):
        self.max_speed = 33.33     # 120 km/h
        self.max_accel = 2.0
        self.max_decel = 4.5
        self.reaction = 1.0
        self.min_gap = 5.0

    def safe_speed_kmh(self, v, lead_v, gap):
        v_des = min(self.max_speed, v + self.max_accel * config.DT)
        if gap > self.min_gap:
            denom = self.reaction + (v + lead_v) / (2 * self.max_decel + 1e-3)
            v_safe = lead_v + (gap - self.min_gap) / denom
        else:
            v_safe = 0.0
        return max(0.0, min(v_des, v_safe)) * 3.6


class NPCAgent(BasicAgent):
    def __init__(self, vehicle, manager, target_speed):
        # Softer lateral PID + capped steering than CARLA's defaults (K_P 1.95,
        # max_steer 0.8) so lane changes are gradual and don't fling cars into
        # the barrier.
        opt = {
            'dt': config.DT,
            'lateral_control_dict': {'K_P': 1.0, 'K_I': 0.0, 'K_D': 0.1, 'dt': config.DT},
            'longitudinal_control_dict': {'K_P': 1.0, 'K_I': 0.05, 'K_D': 0.0, 'dt': config.DT},
            'max_steering': 0.6,
            'max_throttle': 0.85,
        }
        super().__init__(vehicle, target_speed=target_speed, opt_dict=opt)
        self._veh = vehicle
        self.manager = manager
        self.cf = manager.cf

        self.base_speed = target_speed
        self.target_speed = target_speed
        self.detection_distance = 60.0
        self.last_steer = 0.0

        self.mode = 'ambient'      # 'ambient' | 'cutin' | 'block'
        self.brake_latch = False
        self.ignore_safety = False
        self.lc_until = 0.0        # no lane change before this time (cooldown)
        self.blinker = None        # current turn-signal side

        # Explicit forward route + no auto-extend, so cars never pick a random
        # branch at a junction and U-turn.
        self._local_planner._stop_waypoint_creation = True

    # -- routing ------------------------------------------------------------
    @staticmethod
    def _most_aligned(cur_wp, candidates):
        if not candidates:
            return None
        f = cur_wp.transform.get_forward_vector()
        best, best_dot = candidates[0], -2.0
        for wp in candidates:
            nf = wp.transform.get_forward_vector()
            dot = f.x * nf.x + f.y * nf.y
            if dot > best_dot:
                best, best_dot = wp, dot
        return best

    def _forward_plan(self, start_wp, first=None,
                      length=config.ROUTE_LENGTH_M, step=config.ROUTE_STEP_M):
        if first is not None:
            plan, cur = [(first, RoadOption.LANEFOLLOW)], first
        else:
            plan, cur = [(start_wp, RoadOption.LANEFOLLOW)], start_wp
        for _ in range(int(length / step)):
            nxt = cur.next(step)
            if not nxt:
                break
            cur = self._most_aligned(cur, nxt)
            plan.append((cur, RoadOption.LANEFOLLOW))
        if plan:
            self._local_planner.set_global_plan(plan, stop_waypoint_creation=True, clean_queue=True)

    def set_forward_plan(self, start_wp):
        self._forward_plan(start_wp)

    def change_lane(self, lane_wp, blinker=None):
        """Smoothly merge into lane_wp's lane: aim at a point well AHEAD in that
        lane (>= LANE_CHANGE_MIN_AHEAD, or LANE_CHANGE_TIME seconds at current
        speed) so the path curves over distance instead of snapping sideways."""
        ahead = max(config.LANE_CHANGE_MIN_AHEAD, speed_mps(self._veh) * config.LANE_CHANGE_TIME)
        nxt = lane_wp.next(ahead)
        target = nxt[-1] if nxt else lane_wp
        self._forward_plan(target, first=target)
        self.lc_until = time.time() + config.LANE_CHANGE_COOLDOWN
        self.set_blinker(blinker)

    def can_change_lane(self):
        return time.time() >= self.lc_until

    def set_blinker(self, side):
        """side in {'left','right',None}. Best-effort turn signals for realism."""
        if side == self.blinker:
            return
        self.blinker = side
        try:
            ls = carla.VehicleLightState.NONE
            if side == 'left':
                ls = carla.VehicleLightState.LeftBlinker
            elif side == 'right':
                ls = carla.VehicleLightState.RightBlinker
            self._veh.set_light_state(carla.VehicleLightState(ls))
        except Exception:
            pass

    def resume_forward(self):
        wp = self.manager.map.get_waypoint(self._veh.get_location(),
                                           project_to_road=True,
                                           lane_type=carla.LaneType.Driving)
        if wp:
            self.set_forward_plan(wp)

    def make_ambient(self):
        self.mode = 'ambient'
        self.brake_latch = False
        self.ignore_safety = False
        self.target_speed = self.base_speed
        self.resume_forward()

    # -- control ------------------------------------------------------------
    def _steer_limited(self, ctrl):
        target = clamp(ctrl.steer, -0.6, 0.6)
        ctrl.steer = clamp(self.last_steer + clamp(target - self.last_steer, -0.1, 0.1), -0.6, 0.6)
        self.last_steer = ctrl.steer
        return ctrl

    def run_step(self):
        veh = self._veh
        if not veh.is_alive:
            return carla.VehicleControl(brake=1.0)

        if self.brake_latch:
            return self._steer_limited(carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0))

        target = self.target_speed
        my_speed = speed_mps(veh)
        emergency = None

        if not self.ignore_safety:
            vehicles = self._world.get_actors().filter('*vehicle*')
            hazard, obstacle, dist = self._vehicle_obstacle_detected(
                vehicles, self.detection_distance, up_angle_th=45, low_angle_th=-15)
            if hazard and obstacle is not None:
                lead = speed_mps(obstacle)
                closing = max(0.0, my_speed - lead)
                ttc = dist / closing if closing > 0.1 else 999.0
                if ttc < 1.8 or dist < self.cf.min_gap:
                    emergency = 1.0
                elif ttc < 3.0:
                    emergency = clamp(0.25 + (3.0 - ttc) * 0.4, 0.2, 0.9)
                else:
                    target = self.cf.safe_speed_kmh(my_speed, lead, dist)

        self._local_planner.set_speed(target)
        ctrl = self._local_planner.run_step()
        if emergency is not None:
            ctrl.throttle = 0.0
            ctrl.brake = emergency
        return self._steer_limited(ctrl)
