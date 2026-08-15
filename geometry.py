import numpy as np
import math
import config as cfg


def get_straight_line(p0, p1, step=cfg.STEP_SIZE):
    dist = math.hypot(p1[0]-p0[0], p1[1]-p0[1])  # euclidean distance
    num_points = max(2, int(dist / step))

    # +1 to include endpoint
    return [(p0[0] + (p1[0]-p0[0])*i/num_points, p0[1] + (p1[1]-p0[1])*i/num_points) for i in range(num_points+1)]


# construction of a cubic line with p1 and p2 as control points


def get_cubic_bezier(p0, p1, p2, p3, num_points=cfg.BEZIER_PTS):
    pts = []
    for t in np.linspace(0, 1, num_points):
        x = (1-t)**3 * p0[0] + 3*(1-t)**2 * t * p1[0] + \
            3*(1-t) * t**2 * p2[0] + t**3 * p3[0]
        y = (1-t)**3 * p0[1] + 3*(1-t)**2 * t * p1[1] + \
            3*(1-t) * t**2 * p2[1] + t**3 * p3[1]
        pts.append((x, y))
    return pts


def resample_polyline(points, step=cfg.STEP_SIZE):
    """Re-space a polyline so consecutive waypoints are (almost) `step` apart.

    Concatenating a straight line with a Bezier leaves duplicated points at the
    joins and a spacing that varies with the curvature. Both break the rest of
    the simulator, which converts waypoint indices into metres by multiplying by
    STEP_SIZE (see Vehicle.check_future_collision). Resampling by arc length
    makes that conversion exact and drops the duplicates.
    """
    # drop repeated points, otherwise zero-length segments break the interpolation
    clean = [points[0]]
    for p in points[1:]:
        if math.hypot(p[0]-clean[-1][0], p[1]-clean[-1][1]) > 1e-9:
            clean.append(p)
    if len(clean) < 2:
        return clean

    # cumulative arc length of the original polyline
    cum = [0.0]
    for a, b in zip(clean, clean[1:]):
        cum.append(cum[-1] + math.hypot(b[0]-a[0], b[1]-a[1]))
    total = cum[-1]

    # number of intervals closest to the requested spacing (at least one)
    num_intervals = max(1, round(total / step))

    out = []
    seg = 0
    for k in range(num_intervals + 1):
        target = total * k / num_intervals  # distance along the path
        while seg < len(cum) - 2 and cum[seg+1] < target:
            seg += 1
        span = cum[seg+1] - cum[seg]
        t = 0.0 if span <= 0 else (target - cum[seg]) / span
        x0, y0 = clean[seg]
        x1, y1 = clean[seg+1]
        out.append((x0 + (x1-x0)*t, y0 + (y1-y0)*t))
    return out


def polygons_overlap(poly_a, poly_b):
    """Separating axis test between two convex polygons.

    Used to tell an actual body-on-body collision from the conservative
    COLLISION_RADIUS the planner works with.
    """
    for poly in (poly_a, poly_b):
        for i in range(len(poly)):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % len(poly)]
            # normal of the edge, it is a candidate separating axis
            nx, ny = -(y2 - y1), (x2 - x1)
            norm = math.hypot(nx, ny)
            if norm == 0:
                continue
            nx, ny = nx / norm, ny / norm
            proj_a = [nx * px + ny * py for px, py in poly_a]
            proj_b = [nx * px + ny * py for px, py in poly_b]
            if max(proj_a) < min(proj_b) or max(proj_b) < min(proj_a):
                return False  # a separating axis exists, no overlap
    return True


def _route(maneuver, *segments):
    """Join the segments of a route and return (waypoints, maneuver)."""
    points = []
    for seg in segments:
        points.extend(seg)
    return resample_polyline(points), maneuver


# function to generate routes and save them in a dictionary together with the
# maneuver performed ('straight', 'left' or 'right')


def generate_routes():
    routes = {}

    RL = cfg.ROAD_LIMIT
    RE = cfg.ROAD_EXT
    LI = cfg.LANE_IN
    LO = cfg.LANE_OUT
    EXTRA = 30.0

    # NORD
    routes[('N', 'S')] = _route(
        'straight',
        get_straight_line((-LI, RL), (-LI, -(RL + EXTRA))))
    routes[('N', 'W')] = _route(
        'right',
        get_straight_line((-LI, RL), (-LI, LO)),
        get_cubic_bezier((-LI, LO), (-LI, LI), (-LI, LI), (-LO, LI)),
        get_straight_line((-LO, LI), (-(RE + EXTRA), LI)))
    routes[('N', 'E')] = _route(
        'left',
        get_straight_line((-LI, RL), (-LI, LO)),
        get_cubic_bezier((-LI, LO), (-LI, LI), (LI, -LI), (LO, -LI)),
        get_straight_line((LO, -LI), (RE + EXTRA, -LI)))

    # SUD
    routes[('S', 'N')] = _route(
        'straight',
        get_straight_line((LI, -RL), (LI, RL + EXTRA)))
    routes[('S', 'E')] = _route(
        'right',
        get_straight_line((LI, -RL), (LI, -LO)),
        get_cubic_bezier((LI, -LO), (LI, -LI), (LI, -LI), (LO, -LI)),
        get_straight_line((LO, -LI), (RE + EXTRA, -LI)))
    routes[('S', 'W')] = _route(
        'left',
        get_straight_line((LI, -RL), (LI, -LO)),
        get_cubic_bezier((LI, -LO), (LI, -LI), (-LI, LI), (-LO, LI)),
        get_straight_line((-LO, LI), (-(RE + EXTRA), LI)))

    # EST
    routes[('E', 'W')] = _route(
        'straight',
        get_straight_line((RL, LI), (-(RL + EXTRA), LI)))
    routes[('E', 'N')] = _route(
        'right',
        get_straight_line((RL, LI), (LO, LI)),
        get_cubic_bezier((LO, LI), (LI, LI), (LI, LI), (LI, LO)),
        get_straight_line((LI, LO), (LI, RE + EXTRA)))
    routes[('E', 'S')] = _route(
        'left',
        get_straight_line((RL, LI), (LO, LI)),
        get_cubic_bezier((LO, LI), (LI, LI), (-LI, -LI), (-LI, -LO)),
        get_straight_line((-LI, -LO), (-LI, -(RE + EXTRA))))

    # OVEST
    routes[('W', 'E')] = _route(
        'straight',
        get_straight_line((-RL, -LI), (RL + EXTRA, -LI)))
    routes[('W', 'S')] = _route(
        'right',
        get_straight_line((-RL, -LI), (-LO, -LI)),
        get_cubic_bezier((-LO, -LI), (-LI, -LI), (-LI, -LI), (-LI, -LO)),
        get_straight_line((-LI, -LO), (-LI, -(RE + EXTRA))))
    routes[('W', 'N')] = _route(
        'left',
        get_straight_line((-RL, -LI), (-LO, -LI)),
        get_cubic_bezier((-LO, -LI), (-LI, -LI), (LI, LI), (LI, LO)),
        get_straight_line((LI, LO), (LI, RE + EXTRA)))

    return routes


ROUTES = generate_routes()
