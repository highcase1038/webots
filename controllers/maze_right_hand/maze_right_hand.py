from controller import Supervisor

# ============================================================
# Right-Hand Maze Solver
# ============================================================
# Goal:
#   Move through a simple maze by following the wall on the right.
#
# Rule:
#   1. If there is a wall in front, turn left.
#   2. If there is no wall on the right, turn right to find the wall.
#   3. Otherwise, move forward while keeping the right wall nearby.
#
# Note:
#   This controller uses Supervisor only to read the robot position
#   so the robot can stop when it reaches the goal area.
# ============================================================

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())

# Read the robot position from the Webots world.
self_node = robot.getSelf()
translation_field = self_node.getField("translation")

# Get the wheel motors.
left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))

# Enable all 8 proximity sensors.
ps = []
for i in range(8):
    sensor = robot.getDevice("ps" + str(i))
    sensor.enable(timestep)
    ps.append(sensor)

# Speed and sensor settings.
BASE_SPEED = 2.0
MAX_SPEED = 4.0
FRONT_THRESHOLD = 90
RIGHT_THRESHOLD = 70
RIGHT_TARGET = 120
KP = 0.02

# Goal area near the red goal block in the original maze.
GOAL_X_MIN = 0.28
GOAL_X_MAX = 0.55
GOAL_Y_MIN = 0.35
GOAL_Y_MAX = 0.58


def clamp(value, minimum, maximum):
    """Keep a value inside a safe range."""
    return max(minimum, min(maximum, value))


def set_speed(left_speed, right_speed):
    """Set wheel speeds with a safety limit."""
    left_speed = clamp(left_speed, -MAX_SPEED, MAX_SPEED)
    right_speed = clamp(right_speed, -MAX_SPEED, MAX_SPEED)
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)


print("Right-Hand Maze Solver started")

while robot.step(timestep) != -1:
    x, y, z = translation_field.getSFVec3f()

    # Stop when the robot reaches the goal area.
    if GOAL_X_MIN <= x <= GOAL_X_MAX and GOAL_Y_MIN <= y <= GOAL_Y_MAX:
        set_speed(0.0, 0.0)
        print("Goal reached!")
        break

    # Front sensors: ps0 and ps7.
    front_value = max(ps[0].getValue(), ps[7].getValue())

    # Right sensors: ps1 and ps2.
    right_value = max(ps[1].getValue(), ps[2].getValue())

    front_wall = front_value > FRONT_THRESHOLD
    right_wall = right_value > RIGHT_THRESHOLD

    if front_wall:
        # Wall in front: turn left.
        set_speed(-1.5, 2.0)

    elif not right_wall:
        # No wall on the right: turn right to find it.
        set_speed(2.2, 0.3)

    else:
        # Follow the right wall using a small proportional correction.
        error = RIGHT_TARGET - right_value
        correction = KP * error
        set_speed(BASE_SPEED + correction, BASE_SPEED - correction)
