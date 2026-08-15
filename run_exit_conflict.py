from main import run_simulation
from scenarios import spawn_all

NAME = "Scenario: Exit Lane Conflict"


def build():
    return spawn_all([
        ('S', 'W', 'cyan'),
        ('N', 'W', 'yellow'),
    ], speed=11.0)


if __name__ == "__main__":
    run_simulation(build(), NAME)
