import random
import time
from enum import Enum
from gpiozero import DistanceSensor
import robot_api as robot


# =========================
# Configuration
# =========================

OBSTACLE_DISTANCE_CM = 25
SIDE_WALL_DISTANCE_CM = 25

STEP_TIME = 0.05

WANDER_SPEED = 300

MAX_TURN_ANGLE = 90
MIN_TURN_ANGLE = 15

BACKUP_SPEED = 250
BACKUP_DURATION = 0.6

TURN_AROUND_SPEED = 300
TURN_180_DURATION = 1.6

FORWARD_CONTINUE_PROB = 0.20

POST_AVOID_GRACE = 0.4
POST_WALL_GRACE = 0.5      # <-- NEW: prevents repeated wall-trigger loops

WALL_TURN_ANGLE = 15       # <-- constant 15°


# =========================
# Sensors
# =========================

sensor_front = DistanceSensor(echo=24, trigger=23, max_distance=2)
sensor_left  = DistanceSensor(echo=22, trigger=27, max_distance=2)
sensor_right = DistanceSensor(echo=20, trigger=21, max_distance=2)

sensor_side_wl = DistanceSensor(echo=19, trigger=26, max_distance=2)
sensor_side_wr = DistanceSensor(echo=16, trigger=25, max_distance=2)


# =========================
# State Machine
# =========================

class State(Enum):
    WANDER_FORWARD = 1
    WANDER_TURN = 2
    AVOID_BACKUP = 3
    AVOID_TURN = 4


state = State.WANDER_FORWARD
state_timer = 0
target_duration = 0

grace_timer = 0
wall_grace = 0   # <-- NEW

turn_direction = None
turn_angle = None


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


def set_forward(speed):
    robot._apply_motor_values(speed, speed, speed, speed)


def set_pivot_left(speed):
    left, right = robot._compute_turn_speeds(speed, 0)
    robot._apply_motor_values(left, left, right, right)


def set_pivot_right(speed):
    left, right = robot._compute_turn_speeds(speed, 0)
    robot._apply_motor_values(right, right, left, left)


def biased_turn_angle():
    mean = 25
    std_dev = 20
    while True:
        angle = random.gauss(mean, std_dev)
        if MIN_TURN_ANGLE <= abs(angle) <= MAX_TURN_ANGLE:
            return angle


# =========================
# Main Controller Loop
# =========================

print("Starting FSM autonomous wandering... (CTRL+C to stop)")

try:
    while True:

        # =========================
        # Global timers
        # =========================

        if grace_timer > 0:
            grace_timer -= STEP_TIME

        if wall_grace > 0:
            wall_grace -= STEP_TIME


        # =========================
        # Sensor interrupts
        # =========================

        if state in [State.WANDER_FORWARD, State.WANDER_TURN]:

            # --- HARD FRONT OBSTACLE ---
            if grace_timer <= 0 and front_obstacle():
                robot.stop()
                state = State.AVOID_BACKUP
                state_timer = 0
                turn_direction = None
                turn_angle = None
                continue

            # --- SIDE WALL AVOIDANCE ---
            if wall_grace <= 0 and state == State.WANDER_FORWARD:

                if left_wall():
                    robot.stop()
                    state = State.WANDER_TURN
                    state_timer = 0
                    turn_direction = "right"
                    turn_angle = WALL_TURN_ANGLE
                    target_duration = duration_for_angle(turn_angle)
                    wall_grace = POST_WALL_GRACE
                    print("SIDE WALL: turning RIGHT 15°")
                    continue

                if right_wall():
                    robot.stop()
                    state = State.WANDER_TURN
                    state_timer = 0
                    turn_direction = "left"
                    turn_angle = WALL_TURN_ANGLE
                    target_duration = duration_for_angle(turn_angle)
                    wall_grace = POST_WALL_GRACE
                    print("SIDE WALL: turning LEFT 15°")
                    continue


        # =========================
        # STATE LOGIC
        # =========================

        if state == State.WANDER_FORWARD:

            if state_timer == 0:
                speed = WANDER_SPEED
                target_duration = random.uniform(1, 3)
                print("STATE: FORWARD")
                set_forward(speed)

            state_timer += STEP_TIME

            if state_timer >= target_duration:
                robot.stop()
                state_timer = 0
                state = State.WANDER_TURN if random.random() > FORWARD_CONTINUE_PROB else State.WANDER_FORWARD

        elif state == State.WANDER_TURN:

            if state_timer == 0:
                if turn_direction is None:
                    turn_direction = random.choice(["left", "right"])
                    turn_angle = biased_turn_angle()
                    target_duration = duration_for_angle(turn_angle)
                    print(f"STATE: TURN {turn_direction.upper()} {turn_angle:.1f}°")

                speed = WANDER_SPEED

            if turn_direction == "left":
                set_pivot_left(speed)
            else:
                set_pivot_right(speed)

            state_timer += STEP_TIME

            if state_timer >= target_duration:
                robot.stop()
                state = State.WANDER_FORWARD
                state_timer = 0
                turn_direction = None
                turn_angle = None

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
                state_timer = 0

        elif state == State.AVOID_TURN:

            if state_timer == 0:
                print("STATE: AVOID_TURN 180°")

            set_pivot_left(TURN_AROUND_SPEED)

            state_timer += STEP_TIME

            if state_timer >= TURN_180_DURATION:
                robot.stop()
                state = State.WANDER_FORWARD
                state_timer = 0
                grace_timer = POST_AVOID_GRACE

        time.sleep(STEP_TIME)

except KeyboardInterrupt:
    print("\nStopping robot.")
    robot.stop()
