import math
import random
from typing import NamedTuple, Sequence, Tuple

import config as cfg
from geometry import ROUTES


class VehicleState(NamedTuple):
    """Immutable snapshot of a vehicle at the beginning of a simulation step.

    Vehicles are updated one after another, so reading the live objects would
    let a vehicle react to positions its neighbours only reach later in the
    same step (making the result depend on the order of the list). Every
    decision is therefore taken against snapshots taken before any vehicle moves.
    """
    id: int
    x: float
    y: float
    yaw: float
    current_v: float
    current_idx: int
    waypoints: Sequence[Tuple[float, float]]


class Vehicle:
    def __init__(self, id, origin, destination, color):
        self.id = id
        self.origin = origin
        self.destination = destination
        self.waypoints, self.maneuver = ROUTES[(origin, destination)]
        self.is_left_turn = self.maneuver == 'left'
        self.x, self.y = self.waypoints[0]  # initial position

        # we assign different velocities with uniform probabilities
        target_v = random.uniform(cfg.V_MIN_SPEED, cfg.V_MAX_SPEED)
        self.original_target_v = target_v
        self.target_v = target_v
        self.current_v = target_v
        self.max_accel, self.max_brake = cfg.MAX_ACCEL, cfg.MAX_BRAKE
        self.wheelbase = cfg.WHEELBASE
        self.max_steer = cfg.MAX_STEER
        self.length, self.width = cfg.V_LENGTH, cfg.V_WIDTH
        self.color = color
        self.wp_idx = 1  # we set the index to follow
        self.current_idx = 0
        self.yaw = math.atan2(
            self.waypoints[1][1] - self.y, self.waypoints[1][0] - self.x)

        # flag that indicate if the vehicle is giving priority to another
        self.is_yielding = False

        self.history = [(self.x, self.y)]  # history for the trajectory

    # ------------------------------------------------------------------
    # scenario setup helpers
    # ------------------------------------------------------------------
    def set_speed(self, speed):
        """Pin cruise and current speed (scenarios use it to remove randomness)."""
        self.original_target_v = self.target_v = self.current_v = speed
        return self

    def place_at_waypoint(self, idx):
        """Teleport the vehicle onto its own path at waypoint `idx`.

        Keeps yaw, wp_idx, current_idx and history consistent with the new
        position: a stale current_idx would make *other* vehicles predict this
        one metres away from where it actually is.
        """
        idx = max(0, min(idx, len(self.waypoints) - 1))
        self.x, self.y = self.waypoints[idx]
        nxt = min(idx + 1, len(self.waypoints) - 1)
        if nxt != idx:
            self.yaw = math.atan2(self.waypoints[nxt][1] - self.y,
                                  self.waypoints[nxt][0] - self.x)
        self.current_idx = idx
        self.wp_idx = min(idx + 1, len(self.waypoints) - 1)
        self.history = [(self.x, self.y)]
        return self

    def offset_backwards(self, distance):
        """Push the vehicle `distance` metres back along its heading.

        Used by the scenarios to stagger the arrivals at the intersection.
        """
        self.x -= math.cos(self.yaw) * distance
        self.y -= math.sin(self.yaw) * distance
        self.current_idx = 0
        self.wp_idx = 1
        self.history = [(self.x, self.y)]
        return self

    # ------------------------------------------------------------------
    # simulation
    # ------------------------------------------------------------------
    def snapshot(self):
        return VehicleState(self.id, self.x, self.y, self.yaw,
                            self.current_v, self.current_idx, self.waypoints)

    def check_future_collision(self, states):
        """Sweep our own path ahead and look for a vehicle that will be there.

        Waypoints are uniformly spaced by cfg.STEP_SIZE (see
        geometry.resample_polyline), so an index difference converts to metres
        by multiplying by STEP_SIZE. The sweep starts at current_idx, i.e. the
        vehicle's actual position along the path, so the metres we travel and
        the metres the others travel are measured from the same instant.
        """
        step_size = cfg.STEP_SIZE
        scan_limit = min(self.current_idx + cfg.SCAN_STEPS_VEHICLE,
                         len(self.waypoints))
        # speed we assume for ourselves while covering the swept path
        v_eff = max(cfg.MIN_PREDICTION_SPEED, self.original_target_v)

        for i in range(self.current_idx, scan_limit):
            px, py = self.waypoints[i]

            dist_to_future_wp = (i - self.current_idx) * step_size
            # we check for a series of time istants if there is a collision
            time_to_reach = min(dist_to_future_wp / v_eff, cfg.MAX_PREDICTION_TIME)

            for other in states:
                if other.id == self.id:
                    continue

                # if the auto is still:
                if other.current_v < cfg.STOPPED_SPEED:
                    other_px, other_py = other.x, other.y

                # if auto is moving:
                else:
                    other_dist_travelled = other.current_v * time_to_reach
                    other_steps_forward = int(other_dist_travelled / step_size)
                    other_future_idx = min(
                        # we limit the index to the last waypoint to avoid out of range
                        other.current_idx + other_steps_forward, len(other.waypoints) - 1)
                    other_px, other_py = other.waypoints[other_future_idx]

                if math.hypot(px - other_px, py - other_py) < cfg.COLLISION_RADIUS:
                    return True, other

        return False, None

    def update(self, dt, states):
        is_emergency, other = self.check_future_collision(states)

        if is_emergency:
            # relative angle between the two vehicles
            heading_diff = abs(
                (other.yaw - self.yaw + math.pi) % (2 * math.pi) - math.pi)

            # if the angle is less than 45 the direction is similar
            if heading_diff < (math.pi / 4):
                # car following scenario
                self.target_v = min(self.target_v, other.current_v)
            else:
                # crossing traffic: stop and let it clear
                self.target_v = 0.0

        # deceleration before turning
        if self.maneuver != 'straight' and not self.is_yielding:
            dist_to_center = math.hypot(self.x, self.y)
            if cfg.PRE_CURVE_DIST_MIN < dist_to_center < cfg.PRE_CURVE_DIST_MAX:
                # we use min in order to manage also lower velocities
                self.target_v = min(self.target_v, cfg.PRE_CURVE_SPEED)

        if self.current_v < self.target_v:  # we use min to avoid overshooting the target velocity
            self.current_v = min(
                self.target_v, self.current_v + self.max_accel * dt)
        elif self.current_v > self.target_v:  # we use max to avoid overshooting the target velocity
            self.current_v = max(
                self.target_v, self.current_v - self.max_brake * dt)

        if self.current_v <= cfg.RESIDUAL_SPEED:
            self.current_v = 0.0
            self.history.append((self.x, self.y))
            return

        lookahead = max(cfg.LOOKAHEAD_MIN, self.current_v *
                        cfg.LOOKAHEAD_FACTOR)
        for i in range(self.wp_idx, len(self.waypoints)):
            tx, ty = self.waypoints[i]  # target waypoint
            if math.hypot(tx - self.x, ty - self.y) > lookahead:
                # once we are beyond the lookahead distance, we set the waypoint index to follow
                self.wp_idx = i
                break

        if self.wp_idx >= len(self.waypoints) - 1:
            # in order to have a valid index for the last waypoint
            self.wp_idx = len(self.waypoints) - 1
            delta = 0.0  # steering angle to zero
        else:
            # redundant but useful for clarity
            tx, ty = self.waypoints[self.wp_idx]
            # angle between the vehicle's heading and the target waypoint
            alpha = math.atan2(ty - self.y, tx - self.x) - self.yaw
            alpha = (alpha + math.pi) % (2 * math.pi) - \
                math.pi  # normalize to [-pi, pi]
            # distance to the target waypoint, we use max to avoid division by zero
            Ld = max(0.1, math.hypot(tx - self.x, ty - self.y))
            # r = Ld**2/2*y, y = Ld*sin(alpha), tan(delta) = L/r
            delta = math.atan2(2.0 * self.wheelbase * math.sin(alpha), Ld)
            delta = max(-self.max_steer, min(self.max_steer, delta))

        self.x += self.current_v * math.cos(self.yaw) * dt
        self.y += self.current_v * math.sin(self.yaw) * dt
        self.yaw += (self.current_v / self.wheelbase) * \
            math.tan(delta) * dt  # w = v/r, r = L/tan(delta)

        self._advance_current_idx()
        self.history.append((self.x, self.y))

    def _advance_current_idx(self):
        """Track the waypoint closest to the vehicle, searching forward only."""
        search_limit = min(self.current_idx + cfg.IDX_SEARCH_WINDOW,
                           len(self.waypoints))
        min_dist = float('inf')
        for i in range(self.current_idx, search_limit):
            dist = math.hypot(
                self.waypoints[i][0] - self.x, self.waypoints[i][1] - self.y)
            if dist < min_dist:
                min_dist = dist
                self.current_idx = i  # assign the closest waypoint index to the current position

    def get_polygon(self):
        cos_y, sin_y = math.cos(self.yaw), math.sin(self.yaw)
        # distance of front and rear wrt the center
        front_axle_to_bumper, rear_axle_to_bumper = cfg.FRONT_TO_BUMPER, cfg.REAR_TO_BUMPER
        w = self.width / 2
        # 4 points of the polygon
        pts = [(front_axle_to_bumper, w), (front_axle_to_bumper, -w),
               (rear_axle_to_bumper, -w), (rear_axle_to_bumper, w)]
        # 4 points of the rotated polygon
        # 2d rotation and translation(counterclockwise)
        return [(self.x + px*cos_y - py*sin_y, self.y + px*sin_y + py*cos_y) for px, py in pts]
