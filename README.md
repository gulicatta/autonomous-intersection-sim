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
pip install matplotlib numpy