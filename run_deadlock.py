import math
import config as cfg
from vehicle import Vehicle
from main import run_simulation

if __name__ == "__main__":
    v1 = Vehicle(id=1, origin='N', destination='S', color='yellow')
    v2 = Vehicle(id=2, origin='S', destination='N', color='cyan')
    v3 = Vehicle(id=3, origin='E', destination='W', color='magenta')
    v4 = Vehicle(id=4, origin='W', destination='E', color='white')

    veicoli = [v1, v2, v3, v4]
    for v in veicoli:
        v.original_target_v = 12.0
        v.target_v = 12.0
        v.current_v = 12.0

        offset = cfg.START_OFFSET
        v.x -= math.cos(v.yaw) * offset
        v.y -= math.sin(v.yaw) * offset
        v.history = [(v.x, v.y)]

    run_simulation(veicoli, "Scenario: Deadlock (4 Simultaneous Vehicles)")
