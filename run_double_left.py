from main import run_simulation
from scenarios import spawn_all

NAME = "Scenario: Double Frontal Left Turn"


def build():
    return spawn_all([
        ('S', 'W', 'cyan'),
        ('N', 'E', 'yellow'),
    ])


if __name__ == "__main__":
    run_simulation(build(), NAME)
