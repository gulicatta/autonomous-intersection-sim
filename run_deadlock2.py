from main import run_simulation
from scenarios import spawn_all

NAME = "Scenario: Deadlock (3 Vehicles)"


def build():
    return spawn_all([
        ('W', 'E', 'cyan'),
        ('N', 'S', 'yellow'),
        ('S', 'W', 'magenta'),
    ])


if __name__ == "__main__":
    run_simulation(build(), NAME)
