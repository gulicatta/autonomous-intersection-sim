from main import run_simulation
from scenarios import spawn_all

NAME = "Scenario: Left Turn Conflict"


def build():
    return spawn_all([
        ('N', 'S', 'yellow'),
        ('S', 'W', 'cyan'),
    ])


if __name__ == "__main__":
    run_simulation(build(), NAME)
