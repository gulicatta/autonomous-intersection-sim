"""Helpers shared by the run_*.py scenario scripts."""

import config as cfg
from vehicle import Vehicle


def spawn(id, origin, destination, color,
          offset=cfg.START_OFFSET, speed=None, waypoint=None):
    """Build a vehicle already placed at its starting point.

    offset   metres behind the beginning of the route, used to stagger arrivals
    speed    pins cruise and current speed instead of drawing them at random
    waypoint spawns the vehicle directly on its route at that waypoint index
    """
    if waypoint is not None and offset:
        raise ValueError("use either 'offset' or 'waypoint', not both")

    v = Vehicle(id, origin, destination, color)
    if speed is not None:
        v.set_speed(speed)
    if waypoint is not None:
        v.place_at_waypoint(waypoint)
    elif offset:
        v.offset_backwards(offset)
    return v


def spawn_all(specs, offset=cfg.START_OFFSET, speed=None):
    """Build several vehicles from (origin, destination, color) triples."""
    return [spawn(i + 1, origin, destination, color, offset=offset, speed=speed)
            for i, (origin, destination, color) in enumerate(specs)]
