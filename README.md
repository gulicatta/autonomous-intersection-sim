# Autonomous Intersection Management (AIM) Simulator

A Python-based 2D simulation engine to test and visualize intersection management algorithms for Autonomous Vehicles (AVs). The simulator uses a decentralized logic for right-of-way management, collision avoidance, and deadlock resolution.

## Key Features

* **Realistic Kinematic Model:** Vehicles follow trajectories based on the kinematic bicycle model, computing steering angle and yaw based on the vehicle's wheelbase and lookahead points.
* **Predictive Collision Avoidance:** Vehicles scan future waypoints and calculate the estimated time of arrival to avoid imminent collisions, adapting their speed dynamically.
* **Dynamic Right-of-Way Management:** Includes advanced logic to establish right-of-way at stop lines and a built-in Deadlock Breaker to resolve gridlocks when multiple vehicles arrive simultaneously.
* **Real-Time Rendering:** Smooth visualization of the intersection, past trajectories, and vehicle bounding boxes using `matplotlib`.

## Physics and Simulation Specs

The simulator is highly customizable via the `config.py` file. Key parameters include:
* **Speed:** Ranging from 11.0 to 14.0 m/s (with a pre-curve speed reduction to 6.5 m/s).
* **Acceleration/Deceleration:** Max acceleration of 3.0 m/s², max braking of 8.0 m/s², and a comfort deceleration of 3.5 m/s².
* **Vehicle Geometry:** Length 4.5m, Width 2.0m, Wheelbase 2.8m, Max Steer 35°.
* **Safety:** Collision radius of 3.5m, dynamic safe gap based on speed, and an emergency stopping distance of 6.5m.

## Included Scenarios

The project includes several ready-to-use scripts to test edge cases and specific behaviors of the algorithm:

* `run_asynchronous.py`: Vehicles arriving at the intersection with staggered timings.
* `run_car_following.py`: Tests safety distance maintenance and speed adaptation between a slow and a fast vehicle.
* `run_deadlock.py` / `run_deadlock2.py`: Simulates and resolves 4-vehicle and 3-vehicle simultaneous gridlocks.
* `run_double_left.py` / `run_triple_left.py`: Handles multiple simultaneous left turns under high stress.
* `run_exit_conflict.py` / `run_left_turn.py`: Resolves trajectory conflicts on exit lanes and during turns.
* `run_two_left_one_straight.py`: A mixed scenario with complex trajectory crossings.
* `run_random.py`: Procedural generation of random traffic to test overall reliability.

## Installation & Usage

### Requirements
* Python 3.8+
* Required libraries: `matplotlib`, `numpy`

```bash
pip install -r requirements.txt
```

### Running a scenario

```bash
python3 run_deadlock.py
```

Every `run_*.py` script exposes a `build()` function returning the vehicles and a
`NAME` constant, so a scenario can also be driven from your own code:

```python
from main import run_simulation
import run_deadlock

summary = run_simulation(run_deadlock.build(), run_deadlock.NAME)
# {'steps': 260, 'completed': True, 'remaining': 0, 'collisions': 0}
```

`run_random.py` accepts a vehicle count and a seed for reproducible traffic:

```bash
python3 run_random.py --vehicles 4 --seed 7
```

### Regression check

`check_scenarios.py` replays every scenario headlessly (`render=False`) and
verifies the two guarantees of the algorithm: no vehicle bodies ever overlap and
every vehicle clears the intersection.

```bash
python3 check_scenarios.py
```

## Project structure

| File | Role |
| --- | --- |
| `config.py` | All tunable parameters (physics, geometry, safety thresholds) |
| `geometry.py` | Route construction, arc-length resampling, polygon overlap test |
| `vehicle.py` | Kinematic bicycle model, pure-pursuit control, predictive collision check |
| `intersection_manager.py` | Right-of-way rules, path-crossing detection, stop-line distances |
| `main.py` | Simulation loop, car following, deadlock breaker, rendering |
| `scenarios.py` | Helpers to spawn and place vehicles |
| `visualization.py` | Static drawing of the intersection |
| `check_scenarios.py` | Headless regression run of all the scenarios |

## Implementation notes

* **Uniform waypoints.** Routes are built by joining straight segments and cubic
  Beziers and are then resampled at a constant `STEP_SIZE` spacing. The control
  and prediction code converts waypoint indices into metres, so a uniform
  spacing is what keeps that conversion exact.
* **Simultaneous update.** Every decision taken during a step reads an immutable
  snapshot of the vehicles captured before any of them moves, so the outcome
  does not depend on the order of the vehicle list.