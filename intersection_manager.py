import math
import config as cfg

STOP_LINE_RADIUS = cfg.STOP_LINE_RADIUS


def get_vehicle_state(v):
    dist = math.hypot(v.x, v.y)
    # direction vector: positive if the vehicle is moving towards the origin, negative if moving away
    dot = -(v.x * math.cos(v.yaw) + v.y * math.sin(v.yaw))
    if dist < STOP_LINE_RADIUS:
        return "INSIDE"
    if dot > 0:
        return "APPROACHING"
    return "LEAVING"


def paths_cross_statically(v1, v2):
    for p1 in v1.waypoints:
        # ignore the points too far from the origin
        if math.hypot(p1[0], p1[1]) > cfg.STATIC_CROSS_RADIUS:
            continue
        for p2 in v2.waypoints:
            if math.hypot(p2[0], p2[1]) > cfg.STATIC_CROSS_RADIUS:
                continue
            if math.hypot(p1[0] - p2[0], p1[1] - p2[1]) < cfg.COLLISION_RADIUS:
                return True
    return False


def check_right_of_way(v1, v2):  # calculte who has the right to pass
    right_of = {'W': 'S', 'S': 'E', 'E': 'N', 'N': 'W'}
    opposite = {'W': 'E', 'E': 'W', 'N': 'S', 'S': 'N'}
    if v2.origin == right_of[v1.origin]:
        return False
    if v1.origin == right_of[v2.origin]:
        return True
    if v2.origin == opposite[v1.origin]:
        if v1.is_left_turn and not v2.is_left_turn:
            return False
        if v2.is_left_turn and not v1.is_left_turn:
            return True
    return None


def calculate_safe_stop_speed(dist_to_stop):
    # considering vi = output and vf = 0
    return 0.0 if dist_to_stop <= cfg.STOP_DIST_THRESHOLD else math.sqrt(2 * cfg.COMFORT_DECEL * dist_to_stop)
