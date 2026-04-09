import math
import matplotlib.pyplot as plt
import config as cfg

from intersection_manager import (
    get_vehicle_state,
    paths_cross_statically,
    check_right_of_way,
    calculate_safe_stop_speed,
    STOP_LINE_RADIUS
)
from visualization import draw_intersection


def run_simulation(vehicles, scenario_name="AIM Simulation"):
    finished_trajectories = []

    plt.ion()  # allow to show the plot without blocking the execution, so we can update it in real time
    fig, ax = plt.subplots(figsize=(8, 8))  # object, area
    active_deadlock_breaker = None
    dt = cfg.DT

    for step in range(cfg.MAX_STEPS):  # main loop
        active_vehicles = []
        for v in vehicles:
            if abs(v.x) < cfg.ACTIVE_BOUNDARY and abs(v.y) < cfg.ACTIVE_BOUNDARY:
                active_vehicles.append(v)
            else:
                finished_trajectories.append(
                    {'color': v.color, 'history': v.history})

        vehicles = active_vehicles

        for v in vehicles:  # reset target speed and yielding status at the beginning of each step
            v.target_v = v.original_target_v
            v.is_yielding = False

        for v in vehicles:
            min_dist, obs_speed = float('inf'), 0.0
            sweep_limit = min(
                v.wp_idx + cfg.SCAN_STEPS_TOWER, len(v.waypoints))
            for p in v.waypoints[v.wp_idx: sweep_limit]:
                for other in vehicles:
                    if other.id == v.id:
                        continue
                    if math.hypot(p[0] - other.x, p[1] - other.y) < cfg.COLLISION_RADIUS:
                        dx, dy = other.x - v.x, other.y - v.y
                        if (math.cos(v.yaw) * dx + math.sin(v.yaw) * dy) > 0:
                            dist = math.hypot(dx, dy)
                            if dist < min_dist:
                                min_dist, obs_speed = dist, other.current_v

            if min_dist < float('inf'):  # if we detected an obstacle
                safe_gap = cfg.SAFE_GAP_BASE + v.current_v * \
                    cfg.SAFE_GAP_FACTOR  # dynamic safe gap based on current speed
                if min_dist < safe_gap:  # for car following
                    v.is_yielding, v.target_v = True, min(
                        v.target_v, obs_speed)
                if min_dist < cfg.EMERGENCY_DIST:
                    v.target_v = v.current_v = 0.0

        if active_deadlock_breaker is not None:
            breaker_vehicle = next(
                # we either get a vehicle or none
                (v for v in vehicles if v.id == active_deadlock_breaker), None)
            # not br_ve to avoid crashes
            if not breaker_vehicle or get_vehicle_state(breaker_vehicle) == "LEAVING":
                active_deadlock_breaker = None

        if active_deadlock_breaker is None:
            approaching_vehicles = [
                v for v in vehicles if get_vehicle_state(v) == "APPROACHING"]

            if len(approaching_vehicles) >= 3:
                if all(max(0.0, math.hypot(v.x, v.y) - cfg.STOP_LINE_RADIUS) < 1.0 for v in approaching_vehicles) and \
                   all(v.current_v < 0.1 for v in approaching_vehicles):  # if vehicles are still and at stop line:

                    natural_yielders = set()  # we create a set in order not to have duplicates
                    for i in range(len(approaching_vehicles)):
                        for j in range(i + 1, len(approaching_vehicles)):
                            v1, v2 = approaching_vehicles[i], approaching_vehicles[j]
                            if v1.origin == v2.origin or not paths_cross_statically(v1, v2):
                                continue

                            rw = check_right_of_way(v1, v2)
                            if rw is True:
                                natural_yielders.add(v2.id)
                            elif rw is False:
                                natural_yielders.add(v1.id)
                            else:  # if they have the same right of way, we make the one farther from the stop line yield
                                d1 = max(0.0, math.hypot(
                                    v1.x, v1.y) - cfg.STOP_LINE_RADIUS)
                                d2 = max(0.0, math.hypot(
                                    v2.x, v2.y) - cfg.STOP_LINE_RADIUS)
                                if d1 <= d2:
                                    natural_yielders.add(v2.id)
                                else:
                                    natural_yielders.add(v1.id)

                    if len(natural_yielders) == len(approaching_vehicles):  # deadlock detected
                        active_deadlock_breaker = min(
                            v.id for v in approaching_vehicles)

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
                    d1 = max(0.0, math.hypot(v1.x, v1.y) - STOP_LINE_RADIUS)
                    d2 = max(0.0, math.hypot(v2.x, v2.y) - STOP_LINE_RADIUS)
                    rw = check_right_of_way(v1, v2)

                    # deadlock braker
                    if active_deadlock_breaker is not None and (v1.id == active_deadlock_breaker or v2.id == active_deadlock_breaker):
                        yielder = v2 if v1.id == active_deadlock_breaker else v1
                    else:
                        # normal logic
                        if rw is True:
                            yielder = v2
                        elif rw is False:
                            yielder = v1
                        else:
                            yielder = v2 if d1 <= d2 else v1

                if yielder:
                    dist_to_stop = max(0.0, math.hypot(
                        yielder.x, yielder.y) - STOP_LINE_RADIUS)
                    stop_speed = calculate_safe_stop_speed(dist_to_stop)
                    if stop_speed < yielder.target_v:
                        yielder.target_v, yielder.is_yielding = stop_speed, True

        ax.clear()
        draw_intersection(ax)
        ax.set_xlim(-cfg.PLOT_LIMIT, cfg.PLOT_LIMIT)
        ax.set_ylim(-cfg.PLOT_LIMIT, cfg.PLOT_LIMIT)
        ax.set_title(scenario_name, color='white',
                     fontsize=12, fontweight='bold')
        fig.patch.set_facecolor('#1e1e1e')

        for ft in finished_trajectories:
            hx = [p[0] for p in ft['history']]
            hy = [p[1] for p in ft['history']]
            ax.plot(hx, hy, color=ft['color'], linestyle='-',
                    linewidth=2, alpha=0.5, zorder=3)

        for v in vehicles:
            v.update(dt, vehicles)

            wx = [p[0] for p in v.waypoints]
            wy = [p[1] for p in v.waypoints]
            ax.plot(wx, wy, color=v.color, linestyle='--',
                    linewidth=1.5, alpha=0.4, zorder=2)

            hx = [p[0] for p in v.history]
            hy = [p[1] for p in v.history]
            ax.plot(hx, hy, color=v.color, linestyle='-',
                    linewidth=2, alpha=0.8, zorder=3)

            edge = 'red' if v.is_yielding else 'black'
            ax.add_patch(plt.Polygon(v.get_polygon(), facecolor=v.color,
                         # with facecolor we fill the rectangle starting from the four points
                                     edgecolor=edge, linewidth=2, zorder=5))

        if not vehicles:
            break

        plt.pause(cfg.RENDER_PAUSE)

    plt.ioff()
    plt.show()
