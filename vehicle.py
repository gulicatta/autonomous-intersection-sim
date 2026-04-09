import math
import random
import config as cfg
from geometry import ROUTES


class Vehicle:
    def __init__(self, id, origin, destination, color):
        self.id = id
        self.origin = origin
        self.destination = destination
        self.waypoints, self.is_left_turn, self.maneuver = ROUTES[(
            origin, destination)]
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

    def check_future_collision(self, all_vehicles):
        look_ahead_steps = cfg.SCAN_STEPS_VEHICLE
        scan_limit = min(self.wp_idx + look_ahead_steps, len(self.waypoints))
        step_size = cfg.STEP_SIZE

        for i in range(self.wp_idx, scan_limit):
            px, py = self.waypoints[i]

            v_eff = max(3.0, self.original_target_v)
            dist_to_future_wp = (i - self.wp_idx) * step_size
            # we check for a series of time istants if there is a collision
            time_to_reach = min(dist_to_future_wp / v_eff, 4.0)

            for other in all_vehicles:
                if other.id == self.id:
                    continue

                # if the auto is still:
                if other.current_v < 0.5:
                    other_px, other_py = other.x, other.y

                # if auto is moving:
                else:
                    actual_idx = other.current_idx

                    other_dist_travelled = other.current_v * time_to_reach
                    other_steps_forward = int(other_dist_travelled / step_size)
                    other_future_idx = min(
                        # we limit the index to the last waypoint to avoid out of range
                        actual_idx + other_steps_forward, len(other.waypoints) - 1)
                    other_px, other_py = other.waypoints[other_future_idx]

                dist = math.hypot(px - other_px, py - other_py)

                if dist < cfg.COLLISION_RADIUS:
                    # vector position of the other car wrt the future waypoint
                    dx, dy = other_px - px, other_py - py

                    future_yaw = self.yaw  # for the first point we use the current yaw
                    if i > 0:
                        future_yaw = math.atan2(self.waypoints[i][1] - self.waypoints[i-1][1],
                                                self.waypoints[i][0] - self.waypoints[i-1][0])

                    rel_angle = math.atan2(dy, dx) - \
                        future_yaw  # from 0 to 2pi
                    rel_angle = (rel_angle + math.pi) % (2 *
                                                         math.pi) - math.pi  # from -pi to pi
                    from_right = 0 < rel_angle < (math.pi / 1.8)

                    # risk of collision, if the other is on the right, the other vehicle object
                    return True, from_right, other

        return False, False, None

    def update(self, dt, all_vehicles):
        is_emergency, _, other_vehicle = self.check_future_collision(
            all_vehicles)

        if is_emergency and other_vehicle is not None:
            # relative angle between the two vehicles
            heading_diff = abs(
                (other_vehicle.yaw - self.yaw + math.pi) % (2 * math.pi) - math.pi)

            # if the angle is less than 45 the direction is similar
            if heading_diff < (math.pi / 4):
                # car following scenario
                self.target_v = min(self.target_v, other_vehicle.current_v)
            else:
                # car from right
                self.target_v = 0.0

        if self.wp_idx >= len(self.waypoints):
            # deceleration after reaching the last waypoint
            self.current_v = max(0, self.current_v - self.max_brake * dt)
            return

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

        if self.current_v <= 0.05:
            self.current_v = 0.0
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

        search_limit = min(self.current_idx + 5, len(self.waypoints))
        min_dist = float('inf')
        for i in range(self.current_idx, search_limit):
            dist = math.hypot(
                self.waypoints[i][0] - self.x, self.waypoints[i][1] - self.y)
            if dist < min_dist:
                min_dist = dist
                self.current_idx = i  # assign the closest waypoint index to the current position

        self.history.append((self.x, self.y))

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
