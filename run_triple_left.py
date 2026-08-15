from main import run_simulation
from scenarios import spawn_all

NAME = "Scenario: Triple Left Turn (Stress Test)"


def build():
    return spawn_all([
        ('S', 'W', 'cyan'),
        ('E', 'S', 'magenta'),
        ('N', 'E', 'yellow'),
    ])


if __name__ == "__main__":
    run_simulation(build(), NAME)
