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


# function to generate routes and save them in a dictionary with left turn information as a boolean


def generate_routes():
    routes = {}

    RL = cfg.ROAD_LIMIT
    RE = cfg.ROAD_EXT
    LI = cfg.LANE_IN
    LO = cfg.LANE_OUT
    EXTRA = 30.0

    # NORD
    routes[('N', 'S')] = (get_straight_line(
        (-LI, RL), (-LI, -(RL + EXTRA))), False, 'straight')
    routes[('N', 'W')] = (get_straight_line((-LI, RL), (-LI, LO)) + get_cubic_bezier((-LI, LO),
                                                                                     (-LI, LI), (-LI, LI), (-LO, LI)) + get_straight_line((-LO, LI), (-(RE + EXTRA), LI)), False, 'right')
    routes[('N', 'E')] = (get_straight_line((-LI, RL), (-LI, LO)) + get_cubic_bezier((-LI, LO),
                                                                                     (-LI, LI), (LI, -LI), (LO, -LI)) + get_straight_line((LO, -LI), (RE + EXTRA, -LI)), True, 'left')

    # SUD
    routes[('S', 'N')] = (get_straight_line(
        (LI, -RL), (LI, RL + EXTRA)), False, 'straight')
    routes[('S', 'E')] = (get_straight_line((LI, -RL), (LI, -LO)) + get_cubic_bezier((LI, -LO),
                                                                                     (LI, -LI), (LI, -LI), (LO, -LI)) + get_straight_line((LO, -LI), (RE + EXTRA, -LI)), False, 'right')
    routes[('S', 'W')] = (get_straight_line((LI, -RL), (LI, -LO)) + get_cubic_bezier((LI, -LO),
                                                                                     (LI, -LI), (-LI, LI), (-LO, LI)) + get_straight_line((-LO, LI), (-(RE + EXTRA), LI)), True, 'left')

    # EST
    routes[('E', 'W')] = (get_straight_line(
        (RL, LI), (-(RL + EXTRA), LI)), False, 'straight')
    routes[('E', 'N')] = (get_straight_line((RL, LI), (LO, LI)) + get_cubic_bezier((LO, LI),
                                                                                   (LI, LI), (LI, LI), (LI, LO)) + get_straight_line((LI, LO), (LI, RE + EXTRA)), False, 'right')
    routes[('E', 'S')] = (get_straight_line((RL, LI), (LO, LI)) + get_cubic_bezier((LO, LI),
                                                                                   (LI, LI), (-LI, -LI), (-LI, -LO)) + get_straight_line((-LI, -LO), (-LI, -(RE + EXTRA))), True, 'left')

    # OVEST
    routes[('W', 'E')] = (get_straight_line(
        (-RL, -LI), (RL + EXTRA, -LI)), False, 'straight')
    routes[('W', 'S')] = (get_straight_line((-RL, -LI), (-LO, -LI)) + get_cubic_bezier((-LO, -LI),
                                                                                       (-LI, -LI), (-LI, -LI), (-LI, -LO)) + get_straight_line((-LI, -LO), (-LI, -(RE + EXTRA))), False, 'right')
    routes[('W', 'N')] = (get_straight_line((-RL, -LI), (-LO, -LI)) + get_cubic_bezier((-LO, -LI),
                                                                                       (-LI, -LI), (LI, LI), (LI, LO)) + get_straight_line((LI, LO), (LI, RE + EXTRA)), True, 'left')

    return routes


ROUTES = generate_routes()
