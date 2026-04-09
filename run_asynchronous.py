import math
import config as cfg
from vehicle import Vehicle
from main import run_simulation

if __name__ == "__main__":
    v1 = Vehicle(id=1, origin='W', destination='E', color='white')
    v2 = Vehicle(id=2, origin='S', destination='N', color='cyan')
    offset_v1 = 0.0
    offset_v2 = 10.0

    for v, off in zip([v1, v2], [offset_v1, offset_v2]):
        v.x -= math.cos(v.yaw) * off
        v.y -= math.sin(v.yaw) * off
        v.history = [(v.x, v.y)]

    run_simulation([v1, v2], "Scenario: Asynchronous Arrival")
