import math

# simulation
DT = 0.1
MAX_STEPS = 600
RENDER_PAUSE = 0.03
ACTIVE_BOUNDARY = 65.0
PLOT_LIMIT = 55.0

# geometry
ROAD_LIMIT = 50.0
ROAD_EXT = 70.0
LANE_IN = 4.0
LANE_OUT = 16.0
# samples used to trace a curve; the route is then resampled at STEP_SIZE, so a
# generous value only buys curve fidelity, not extra waypoints
BEZIER_PTS = 60
STEP_SIZE = 1.0  # spacing between waypoints, in metres (see geometry.resample_polyline)

# visualization
VIS_ROAD_WIDTH = 16.0
VIS_EXT = 60.0
VIS_TOT_LEN = 120.0

# vehicle (physics and dimensions)
V_MIN_SPEED = 11.0
V_MAX_SPEED = 14.0
MAX_ACCEL = 3.0
MAX_BRAKE = 8.0
COMFORT_DECEL = 3.5
WHEELBASE = 2.8
MAX_STEER = math.radians(35)
V_LENGTH = 4.5
V_WIDTH = 2.0
FRONT_TO_BUMPER = 3.6
REAR_TO_BUMPER = -0.9

# behaviour and control
LOOKAHEAD_MIN = 5.0
LOOKAHEAD_FACTOR = 0.7
PRE_CURVE_DIST_MIN = 8.0
PRE_CURVE_DIST_MAX = 20.0
PRE_CURVE_SPEED = 6.5
# sweep horizons, in waypoints ahead of the vehicle's current position
SCAN_STEPS_VEHICLE = 22
SCAN_STEPS_TOWER = 42
IDX_SEARCH_WINDOW = 5  # waypoints scanned forward when re-locating the vehicle

# prediction of the other vehicles' future position
MIN_PREDICTION_SPEED = 3.0  # floor on our own speed, avoids dividing by ~0
MAX_PREDICTION_TIME = 4.0  # we do not trust the prediction beyond this horizon
STOPPED_SPEED = 0.5  # below this a vehicle is predicted to stay where it is
RESIDUAL_SPEED = 0.05  # below this the speed is snapped to zero

# safety and collision
COLLISION_RADIUS = 3.5
STOP_LINE_RADIUS = 12.5
STATIC_CROSS_RADIUS = 14.0
SAFE_GAP_BASE = 6.0
SAFE_GAP_FACTOR = 1.0
EMERGENCY_DIST = 6.5
STOP_DIST_THRESHOLD = 0.5
START_OFFSET = 10.0
