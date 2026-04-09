import math
import config as cfg
from vehicle import Vehicle
from main import run_simulation

if __name__ == "__main__":
    v1 = Vehicle(id=1, origin='S', destination='N', color='yellow')
    v1.original_target_v = 6.0
    v1.target_v = 6.0
    v1.current_v = 6.0

    v2 = Vehicle(id=2, origin='S', destination='N', color='cyan')
    v2.original_target_v = 13.0
    v2.target_v = 13.0
    v2.current_v = 13.0

    v1.x, v1.y = v1.waypoints[25]
    v1.wp_idx = 25

    offset_v2 = cfg.START_OFFSET
    v2.x -= math.cos(v2.yaw) * offset_v2
    v2.y -= math.sin(v2.yaw) * offset_v2

    v1.history = [(v1.x, v1.y)]
    v2.history = [(v2.x, v2.y)]

    run_simulation([v1, v2], "Scenario: Car Following")
