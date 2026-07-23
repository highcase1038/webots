from controller import Supervisor

# ============================================================
# Simple Right-Hand Maze Solver
# ============================================================
# Goal:
#   Move through a maze by following the wall on the right.
#
# Rule:
#   1. If there is a wall in front, turn left.
#   2. If there is no wall on the right, turn right.
#   3. Otherwise, move forward.
# ============================================================

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())

# Read the robot position from the Webots world.
self_node = robot.getSelf()
translation_field = self_node.getField("translation")

# Get the wheel motors.
left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")

# Set motors to velocity control mode.
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))

# Enable all 8 proximity sensors.
ps = []
for i in range(8):
    sensor = robot.getDevice("ps" + str(i))
    sensor.enable(timestep)
    ps.append(sensor)

# Speed and sensor settings.
FORWARD_SPEED = 2.0      # Normal forward speed
TURN_SPEED = 2.0         # Turning speed
FRONT_THRESHOLD = 90     # Wall detection threshold for front sensors
RIGHT_THRESHOLD = 70     # Wall detection threshold for right sensors

# Goal area.
# The robot stops when it enters this rectangle.
GOAL_X_MIN = 0.28
GOAL_X_MAX = 0.55
GOAL_Y_MIN = 0.35
GOAL_Y_MAX = 0.58


def set_speed(left_speed, right_speed):
    """Set the speed of the left and right wheels."""
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)


print("Right-Hand Maze Solver started")

while robot.step(timestep) != -1:
    # Read robot position.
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

    # Check if there is a wall.
    front_wall = front_value > FRONT_THRESHOLD
    right_wall = right_value > RIGHT_THRESHOLD

    if front_wall:
        # Wall in front: turn left.
        set_speed(-TURN_SPEED, TURN_SPEED)

    elif not right_wall:
        # No wall on the right: turn right to find the wall.
        set_speed(TURN_SPEED, 0.3)

    else:
        # Move forward.
        set_speed(FORWARD_SPEED, FORWARD_SPEED)