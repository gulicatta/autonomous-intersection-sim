import math
import config as cfg
from vehicle import Vehicle
from main import run_simulation

if __name__ == "__main__":
    v1 = Vehicle(id=1, origin='S', destination='W', color='cyan')
    v2 = Vehicle(id=2, origin='E', destination='S', color='magenta')
    v3 = Vehicle(id=3, origin='N', destination='E', color='yellow')

    veicoli = [v1, v2, v3]

    for v in veicoli:
        offset = cfg.START_OFFSET
        v.x -= math.cos(v.yaw) * offset
        v.y -= math.sin(v.yaw) * offset
        v.history = [(v.x, v.y)]

    run_simulation(veicoli, "Scenario: Triple Left Turn (Stress Test)")
