import random
import time
from enum import Enum
from gpiozero import DistanceSensor
import robot_api as robot
import numpy as np


# =========================
# Configuration
# =========================

OBSTACLE_DISTANCE_CM = 25
SIDE_WALL_DISTANCE_CM = 25

STEP_TIME = 0.05

BASE_SPEED = 300        # constant forward speed — never changes during wander

# AR(2) filter coefficients — drive the steering bias.
# Stability requires: |a2| < 1 and |a1| < 1 + a2
r = 0.98
omega = np.pi/32 
AR_A1 = 2*r*np.cos(omega)
AR_A2 = -r*r
AR_SIGMA = 3

MAX_STEER_BIAS = 100     # max ± speed differential between left and right motors

BACKUP_SPEED = 250
BACKUP_DURATION = 0.6

TURN_AROUND_SPEED = 300
TURN_180_DURATION = 1.6

WALL_TURN_ANGLE = 15
POST_AVOID_GRACE = 0.4
POST_WALL_GRACE = 0.5


# =========================
# AR(2) filter state
# =========================

_ar_y1 = 0.0
_ar_y2 = 0.0
_ar_max_amp = 1.0   # running max for soft normalization

def ar2_steering_bias():
    """Return a smooth steering bias in [-MAX_STEER_BIAS, +MAX_STEER_BIAS].
    Positive → turn right (left motor faster), negative → turn left.
    Speed magnitude is unchanged; only the differential varies."""
    global _ar_y1, _ar_y2, _ar_max_amp
    x_n = random.gauss(0, AR_SIGMA)
    y_n = AR_A1 * _ar_y1 + AR_A2 * _ar_y2 + x_n
    _ar_y2 = _ar_y1
    _ar_y1 = y_n
    _ar_max_amp = max(_ar_max_amp * 0.999, abs(y_n), 0.01)
    normalized = y_n / _ar_max_amp              # in [-1, +1]
    return normalized * MAX_STEER_BIAS

# After defining ar2_steering_bias(), warm up the filter
print("Warming up AR(2) filter...")
for _ in range(500):
    ar2_steering_bias()

def set_steered_forward(bias):
    """Drive forward at BASE_SPEED with a left/right differential = bias.
    bias > 0 → veer right, bias < 0 → veer left."""
    left  = int(BASE_SPEED - bias)
    right = int(BASE_SPEED + bias)
    robot._apply_motor_values(left, left, right, right)


# =========================
# Sensors
# =========================

sensor_front   = DistanceSensor(echo=24, trigger=23, max_distance=2)
sensor_left    = DistanceSensor(echo=22, trigger=27, max_distance=2)
sensor_right   = DistanceSensor(echo=20, trigger=21, max_distance=2)
sensor_side_wl = DistanceSensor(echo=19, trigger=26, max_distance=2)
sensor_side_wr = DistanceSensor(echo=16, trigger=25, max_distance=2)


# =========================
# State Machine
# =========================

class State(Enum):
    WANDER       = 1
    AVOID_BACKUP = 2
    AVOID_TURN   = 3


state       = State.WANDER
state_timer = 0.0
grace_timer = 0.0
wall_grace  = 0.0


# =========================
# Helpers
# =========================

def front_obstacle():
    return (
        sensor_front.distance * 100 < OBSTACLE_DISTANCE_CM or
        sensor_left.distance  * 100 < OBSTACLE_DISTANCE_CM or
        sensor_right.distance * 100 < OBSTACLE_DISTANCE_CM
    )

def left_wall():
    return sensor_side_wl.distance * 100 < SIDE_WALL_DISTANCE_CM

def right_wall():
    return sensor_side_wr.distance * 100 < SIDE_WALL_DISTANCE_CM

def duration_for_angle(angle):
    return (angle / 180.0) * TURN_180_DURATION

def set_pivot_left(speed):
    left, right = robot._compute_turn_speeds(speed, 0)
    robot._apply_motor_values(left, left, right, right)

def set_pivot_right(speed):
    left, right = robot._compute_turn_speeds(speed, 0)
    robot._apply_motor_values(right, right, left, left)


# =========================
# Main Controller Loop
# =========================

print("Starting AR(2) smooth steering... (CTRL+C to stop)")

try:
    while True:

        if grace_timer > 0:
            grace_timer -= STEP_TIME
        if wall_grace > 0:
            wall_grace -= STEP_TIME

        # =========================
        # Sensor interrupts (WANDER only)
        # =========================

        if state == State.WANDER:

            if grace_timer <= 0 and front_obstacle():
                robot.stop()
                state = State.AVOID_BACKUP
                state_timer = 0.0
                print("OBSTACLE: backing up")
                time.sleep(STEP_TIME)
                continue

            if wall_grace <= 0:
                if left_wall():
                    robot.stop()
                    deadline = time.time() + duration_for_angle(WALL_TURN_ANGLE)
                    while time.time() < deadline:
                        set_pivot_right(BASE_SPEED)
                        time.sleep(STEP_TIME)
                    robot.stop()
                    wall_grace = POST_WALL_GRACE
                    print("SIDE WALL: deflected right 15°")
                    time.sleep(STEP_TIME)
                    continue

                if right_wall():
                    robot.stop()
                    deadline = time.time() + duration_for_angle(WALL_TURN_ANGLE)
                    while time.time() < deadline:
                        set_pivot_left(BASE_SPEED)
                        time.sleep(STEP_TIME)
                    robot.stop()
                    wall_grace = POST_WALL_GRACE
                    print("SIDE WALL: deflected left 15°")
                    time.sleep(STEP_TIME)
                    continue

        # =========================
        # State logic
        # =========================

        if state == State.WANDER:
            bias = ar2_steering_bias()
            set_steered_forward(bias)

        elif state == State.AVOID_BACKUP:
            if state_timer == 0:
                print("STATE: AVOID_BACKUP")
            robot._apply_motor_values(
                -BACKUP_SPEED, -BACKUP_SPEED,
                -BACKUP_SPEED, -BACKUP_SPEED
            )
            state_timer += STEP_TIME
            if state_timer >= BACKUP_DURATION:
                robot.stop()
                state = State.AVOID_TURN
                state_timer = 0.0

        elif state == State.AVOID_TURN:
            if state_timer == 0:
                print("STATE: AVOID_TURN 180°")
            set_pivot_left(TURN_AROUND_SPEED)
            state_timer += STEP_TIME
            if state_timer >= TURN_180_DURATION:
                robot.stop()
                state = State.WANDER
                state_timer = 0.0
                grace_timer = POST_AVOID_GRACE

        time.sleep(STEP_TIME)

except KeyboardInterrupt:
    print("\nStopping robot.")
    robot.stop()
