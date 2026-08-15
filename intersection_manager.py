import math

import config as cfg


def get_vehicle_state(v):
    dist = math.hypot(v.x, v.y)
    # direction vector: positive if the vehicle is moving towards the origin, negative if moving away
    dot = -(v.x * math.cos(v.yaw) + v.y * math.sin(v.yaw))
    if dist < cfg.STOP_LINE_RADIUS:
        return "INSIDE"
    if dot > 0:
        return "APPROACHING"
    return "LEAVING"


def dist_to_stop_line(v):
    """Metres still to cover before entering the junction (0 once inside)."""
    return max(0.0, math.hypot(v.x, v.y) - cfg.STOP_LINE_RADIUS)


# Routes are static, so whether two of them cross is a property of the
# (origin, destination) pair and can be computed once instead of on every step
# of every pair of vehicles.
_CROSSING_CACHE = {}
_JUNCTION_POINTS_CACHE = {}


def _junction_points(v):
    """Waypoints of a route that fall inside the junction area."""
    key = (v.origin, v.destination)
    points = _JUNCTION_POINTS_CACHE.get(key)
    if points is None:
        points = [p for p in v.waypoints
                  if math.hypot(p[0], p[1]) <= cfg.STATIC_CROSS_RADIUS]
        _JUNCTION_POINTS_CACHE[key] = points
    return points


def paths_cross_statically(v1, v2):
    key1, key2 = (v1.origin, v1.destination), (v2.origin, v2.destination)
    # the relation is symmetric, normalise the key so both orders share an entry
    cache_key = (key1, key2) if key1 <= key2 else (key2, key1)
    cached = _CROSSING_CACHE.get(cache_key)
    if cached is not None:
        return cached

    crosses = False
    for p1 in _junction_points(v1):
        for p2 in _junction_points(v2):
            if math.hypot(p1[0] - p2[0], p1[1] - p2[1]) < cfg.COLLISION_RADIUS:
                crosses = True
                break
        if crosses:
            break

    _CROSSING_CACHE[cache_key] = crosses
    return crosses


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
