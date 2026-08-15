from main import run_simulation
from scenarios import spawn_all

NAME = "Scenario: Deadlock (4 Simultaneous Vehicles)"


def build():
    return spawn_all([
        ('N', 'S', 'yellow'),
        ('S', 'N', 'cyan'),
        ('E', 'W', 'magenta'),
        ('W', 'E', 'white'),
    ], speed=12.0)


if __name__ == "__main__":
    run_simulation(build(), NAME)
