import math

import matplotlib.pyplot as plt

import config as cfg
from intersection_manager import (
    get_vehicle_state,
    dist_to_stop_line,
    paths_cross_statically,
    check_right_of_way,
    calculate_safe_stop_speed,
)
from geometry import polygons_overlap
from visualization import draw_intersection


def count_collisions(vehicles):
    """Number of vehicle pairs whose bodies actually overlap this step."""
    polygons = [v.get_polygon() for v in vehicles]
    return sum(1
               for i in range(len(polygons))
               for j in range(i + 1, len(polygons))
               if polygons_overlap(polygons[i], polygons[j]))


def apply_car_following(vehicles, states):
    """Slow a vehicle down behind the closest obstacle on its own path."""
    for v in vehicles:
        min_dist, obs_speed = float('inf'), 0.0
        sweep_limit = min(v.current_idx + cfg.SCAN_STEPS_TOWER,
                          len(v.waypoints))
        for p in v.waypoints[v.current_idx: sweep_limit]:
            for other in states:
                if other.id == v.id:
                    continue
                if math.hypot(p[0] - other.x, p[1] - other.y) < cfg.COLLISION_RADIUS:
                    dx, dy = other.x - v.x, other.y - v.y
                    # keep only the obstacles in front of us
                    if (math.cos(v.yaw) * dx + math.sin(v.yaw) * dy) > 0:
                        dist = math.hypot(dx, dy)
                        if dist < min_dist:
                            min_dist, obs_speed = dist, other.current_v

        if min_dist == float('inf'):  # no obstacle detected
            continue

        # dynamic safe gap based on current speed
        safe_gap = cfg.SAFE_GAP_BASE + v.current_v * cfg.SAFE_GAP_FACTOR
        if min_dist < safe_gap:  # for car following
            v.is_yielding, v.target_v = True, min(v.target_v, obs_speed)
        if min_dist < cfg.EMERGENCY_DIST:
            # full stop request: braking stays bounded by max_brake, setting
            # current_v here would teleport the speed to zero
            v.target_v = 0.0


def detect_deadlock(vehicles, active_breaker):
    """Return the id of the vehicle allowed to break a gridlock, if any.

    A deadlock is a set of stopped vehicles at the stop line in which every
    single one has a reason to yield to somebody else.
    """
    if active_breaker is not None:
        breaker_vehicle = next(
            # we either get a vehicle or none
            (v for v in vehicles if v.id == active_breaker), None)
        # the breaker keeps its privilege until it has cleared the junction
        if breaker_vehicle is None or get_vehicle_state(breaker_vehicle) == "LEAVING":
            return None
        return active_breaker

    approaching = [v for v in vehicles if get_vehicle_state(v) == "APPROACHING"]
    if len(approaching) < 3:
        return None
    if not all(dist_to_stop_line(v) < 1.0 for v in approaching):
        return None
    if not all(v.current_v < 0.1 for v in approaching):  # vehicles are still
        return None

    natural_yielders = set()  # we use a set in order not to have duplicates
    for i in range(len(approaching)):
        for j in range(i + 1, len(approaching)):
            v1, v2 = approaching[i], approaching[j]
            if v1.origin == v2.origin or not paths_cross_statically(v1, v2):
                continue

            rw = check_right_of_way(v1, v2)
            if rw is True:
                natural_yielders.add(v2.id)
            elif rw is False:
                natural_yielders.add(v1.id)
            else:  # same right of way: the one farther from the stop line yields
                if dist_to_stop_line(v1) <= dist_to_stop_line(v2):
                    natural_yielders.add(v2.id)
                else:
                    natural_yielders.add(v1.id)

    if len(natural_yielders) == len(approaching):  # deadlock detected
        return min(v.id for v in approaching)
    return None


def apply_right_of_way(vehicles, active_breaker):
    """Make the yielding vehicle of each conflicting pair brake at the stop line."""
    for i in range(len(vehicles)):
        for j in range(i + 1, len(vehicles)):
            v1, v2 = vehicles[i], vehicles[j]
            if v1.origin == v2.origin or not paths_cross_statically(v1, v2):
                continue
            s1, s2 = get_vehicle_state(v1), get_vehicle_state(v2)
            if s1 == "LEAVING" or s2 == "LEAVING":
                continue

            yielder = None
            if s1 == "INSIDE" and s2 == "APPROACHING":
                yielder = v2
            elif s2 == "INSIDE" and s1 == "APPROACHING":
                yielder = v1
            elif s1 == "APPROACHING" and s2 == "APPROACHING":
                # the deadlock breaker overrides the normal priority rules
                if active_breaker is not None and active_breaker in (v1.id, v2.id):
                    yielder = v2 if v1.id == active_breaker else v1
                else:
                    rw = check_right_of_way(v1, v2)
                    if rw is True:
                        yielder = v2
                    elif rw is False:
                        yielder = v1
                    else:  # same priority: the closest to the stop line goes first
                        yielder = v2 if dist_to_stop_line(
                            v1) <= dist_to_stop_line(v2) else v1

            if yielder is None:
                continue

            stop_speed = calculate_safe_stop_speed(dist_to_stop_line(yielder))
            if stop_speed < yielder.target_v:
                yielder.target_v, yielder.is_yielding = stop_speed, True


def draw_frame(ax, fig, vehicles, finished_trajectories, scenario_name):
    ax.clear()
    draw_intersection(ax)
    ax.set_xlim(-cfg.PLOT_LIMIT, cfg.PLOT_LIMIT)
    ax.set_ylim(-cfg.PLOT_LIMIT, cfg.PLOT_LIMIT)
    ax.set_title(scenario_name, color='white', fontsize=12, fontweight='bold')
    fig.patch.set_facecolor('#1e1e1e')

    for ft in finished_trajectories:
        hx = [p[0] for p in ft['history']]
        hy = [p[1] for p in ft['history']]
        ax.plot(hx, hy, color=ft['color'], linestyle='-',
                linewidth=2, alpha=0.5, zorder=3)

    for v in vehicles:
        wx = [p[0] for p in v.waypoints]
        wy = [p[1] for p in v.waypoints]
        ax.plot(wx, wy, color=v.color, linestyle='--',
                linewidth=1.5, alpha=0.4, zorder=2)

        hx = [p[0] for p in v.history]
        hy = [p[1] for p in v.history]
        ax.plot(hx, hy, color=v.color, linestyle='-',
                linewidth=2, alpha=0.8, zorder=3)

        edge = 'red' if v.is_yielding else 'black'
        # with facecolor we fill the rectangle starting from the four points
        ax.add_patch(plt.Polygon(v.get_polygon(), facecolor=v.color,
                                 edgecolor=edge, linewidth=2, zorder=5))


def run_simulation(vehicles, scenario_name="AIM Simulation", render=True,
                   max_steps=cfg.MAX_STEPS):
    """Run the scenario and return a small summary of how it went."""
    vehicles = list(vehicles)
    finished_trajectories = []
    active_deadlock_breaker = None
    dt = cfg.DT
    fig = ax = None

    if render:
        plt.ion()  # show the plot without blocking, so we can update it in real time
        fig, ax = plt.subplots(figsize=(8, 8))  # object, area

    steps_done = 0
    collisions = 0
    try:
        for step in range(1, max_steps + 1):  # main loop
            active_vehicles = []
            for v in vehicles:
                if abs(v.x) < cfg.ACTIVE_BOUNDARY and abs(v.y) < cfg.ACTIVE_BOUNDARY:
                    active_vehicles.append(v)
                else:
                    finished_trajectories.append(
                        {'color': v.color, 'history': v.history})
            vehicles = active_vehicles

            if not vehicles:
                break
            steps_done = step  # counted only once the step is actually simulated

            for v in vehicles:  # reset target speed and yielding status every step
                v.target_v = v.original_target_v
                v.is_yielding = False

            # every decision of this step is taken against the same frozen state
            states = [v.snapshot() for v in vehicles]

            apply_car_following(vehicles, states)
            active_deadlock_breaker = detect_deadlock(
                vehicles, active_deadlock_breaker)
            apply_right_of_way(vehicles, active_deadlock_breaker)

            for v in vehicles:
                v.update(dt, states)

            collisions += count_collisions(vehicles)

            if render:
                if not plt.fignum_exists(fig.number):  # window closed by the user
                    break
                draw_frame(ax, fig, vehicles,
                           finished_trajectories, scenario_name)
                plt.pause(cfg.RENDER_PAUSE)
    finally:
        if render:
            plt.ioff()

    # keep the final frame on screen, unless the user already closed the window
    if render and plt.fignum_exists(fig.number):
        plt.show()

    return {'steps': steps_done,
            'completed': not vehicles,
            'remaining': len(vehicles),
            'collisions': collisions}
