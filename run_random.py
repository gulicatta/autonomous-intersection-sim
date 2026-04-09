import random
import math
import config as cfg
from vehicle import Vehicle
from main import run_simulation


def generate_random_scenario(num_vehicles=3):
    num_vehicles = min(num_vehicles, 4)
    all_origins = ['N', 'S', 'E', 'W']
    random.shuffle(all_origins)
    origins = all_origins[:num_vehicles]
    destinations = ['N', 'S', 'E', 'W']
    colors = ['cyan', 'magenta', 'yellow', 'white']

    vehicles = []
    for i in range(num_vehicles):
        orig = origins[i]
        dest = random.choice([d for d in destinations if d != orig])
        v = Vehicle(i+1, orig, dest, colors[i])

        offset = cfg.START_OFFSET
        v.x -= math.cos(v.yaw) * offset
        v.y -= math.sin(v.yaw) * offset
        v.history = [(v.x, v.y)]
        vehicles.append(v)

    return vehicles


if __name__ == "__main__":
    veicoli = generate_random_scenario(3)
    run_simulation(veicoli, "Scenario: Random Traffic")
