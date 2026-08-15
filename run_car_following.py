from main import run_simulation
from scenarios import spawn

NAME = "Scenario: Car Following"


def build():
    # the slow vehicle starts already on its route, the fast one behind it
    return [
        spawn(1, 'S', 'N', 'yellow', offset=0.0, speed=6.0, waypoint=25),
        spawn(2, 'S', 'N', 'cyan', speed=13.0),
    ]


if __name__ == "__main__":
    run_simulation(build(), NAME)
