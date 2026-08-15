"""Headless regression run of every scenario.

Runs each run_*.py scenario without rendering and checks the two properties the
simulator is supposed to guarantee: no vehicle bodies ever overlap, and every
vehicle eventually clears the intersection.

    python3 check_scenarios.py
"""

import importlib
import random
import sys
import time

SCENARIOS = [
    "run_asynchronous",
    "run_car_following",
    "run_deadlock",
    "run_deadlock2",
    "run_double_left",
    "run_exit_conflict",
    "run_left_turn",
    "run_triple_left",
    "run_two_left_one_straight",
    "run_random",
]

SEED = 7


def main():
    print(f"{'scenario':<28}{'steps':>7}{'collisions':>12}{'cleared':>10}{'time':>8}")
    print("-" * 65)

    failures = []
    total_time = 0.0
    for name in SCENARIOS:
        module = importlib.import_module(name)
        random.seed(SEED)  # run_random draws its vehicles at import-time of build()

        start = time.perf_counter()
        result = module.run_simulation(module.build(), name, render=False)
        elapsed = time.perf_counter() - start
        total_time += elapsed

        ok = result['collisions'] == 0 and result['completed']
        if not ok:
            failures.append((name, result))
        print(f"{name:<28}{result['steps']:>7}{result['collisions']:>12}"
              f"{str(result['completed']):>10}{elapsed:>7.2f}s")

    print("-" * 65)
    print(f"{'TOTAL':<28}{'':>7}{'':>12}{'':>10}{total_time:>7.2f}s")

    if failures:
        print("\nFAILED:")
        for name, result in failures:
            print(f"  {name}: {result}")
        return 1
    print("\nAll scenarios passed: no collisions, every vehicle cleared.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
