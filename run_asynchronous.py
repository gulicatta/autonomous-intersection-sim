from main import run_simulation
from scenarios import spawn

NAME = "Scenario: Asynchronous Arrival"


def build():
    return [
        spawn(1, 'W', 'E', 'white', offset=0.0),
        spawn(2, 'S', 'N', 'cyan', offset=10.0),
    ]


if __name__ == "__main__":
    run_simulation(build(), NAME)
