import argparse
import random

from main import run_simulation
from scenarios import spawn

DIRECTIONS = ['N', 'S', 'E', 'W']
COLORS = ['cyan', 'magenta', 'yellow', 'white']

NAME = "Scenario: Random Traffic"


def generate_random_scenario(num_vehicles=3):
    # one vehicle per approach at most, so the origins are drawn without replacement
    num_vehicles = max(1, min(num_vehicles, len(DIRECTIONS)))
    origins = random.sample(DIRECTIONS, num_vehicles)

    return [spawn(i + 1, origin, random.choice([d for d in DIRECTIONS if d != origin]), COLORS[i])
            for i, origin in enumerate(origins)]


build = generate_random_scenario  # same entry point as the other scenarios


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Random traffic scenario")
    parser.add_argument("-n", "--vehicles", type=int, default=3,
                        help="number of vehicles, 1 to 4 (default: 3)")
    parser.add_argument("-s", "--seed", type=int, default=None,
                        help="random seed, for a reproducible scenario")
    args = parser.parse_args()

    if args.seed is not None:
        random.seed(args.seed)

    run_simulation(generate_random_scenario(args.vehicles),
                   "Scenario: Random Traffic")
