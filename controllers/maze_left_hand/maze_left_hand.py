from controller import Supervisor

# ============================================================
# Simple Left-Hand Maze Solver
# ============================================================
# Goal:
#   Move through a maze by following the wall on the left.
#
# Rule:
#   1. If there is a wall in front, turn right.
#   2. If there is no wall on the left, turn left.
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
LEFT_THRESHOLD = 70      # Wall detection threshold for left sensors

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


print("Left-Hand Maze Solver started")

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

    # Left sensors: ps5 and ps6.
    left_value = max(ps[5].getValue(), ps[6].getValue())

    # Check if there is a wall.
    front_wall = front_value > FRONT_THRESHOLD
    left_wall = left_value > LEFT_THRESHOLD

    if front_wall:
        # Wall in front: turn right.
        set_speed(TURN_SPEED, -TURN_SPEED)

    elif not left_wall:
        # No wall on the left: turn left to find the wall.
        set_speed(0.3, TURN_SPEED)

    else:
        # Move forward.
        set_speed(FORWARD_SPEED, FORWARD_SPEED)