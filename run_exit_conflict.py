import math
import config as cfg
from vehicle import Vehicle
from main import run_simulation

if __name__ == "__main__":
    v1 = Vehicle(id=1, origin='S', destination='W', color='cyan')
    v2 = Vehicle(id=2, origin='N', destination='W', color='yellow')

    for v in [v1, v2]:
        v.original_target_v = 11.0
        v.target_v = 11.0
        v.current_v = 11.0

        offset = cfg.START_OFFSET
        v.x -= math.cos(v.yaw) * offset
        v.y -= math.sin(v.yaw) * offset
        v.history = [(v.x, v.y)]

    run_simulation([v1, v2], "Scenario: Exit Lane Conflict")
