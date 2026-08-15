from main import run_simulation
from scenarios import spawn_all

NAME = "Scenario: 2 Left Turns and 1 Straight"


def build():
    return spawn_all([
        ('S', 'W', 'cyan'),
        ('N', 'E', 'yellow'),
        ('E', 'W', 'magenta'),
    ])


if __name__ == "__main__":
    run_simulation(build(), NAME)
