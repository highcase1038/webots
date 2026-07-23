from controller import Robot

# ============================================================
# Line Following Demo
# ============================================================
# Goal:
#   Make the e-puck follow a black line on the floor.
#
# Sensors:
#   gs0 = left ground sensor
#   gs1 = center ground sensor
#   gs2 = right ground sensor
#
# Main idea:
#   On this Webots line-following texture:
#   - Black line usually gives a LOWER sensor value
#   - White floor usually gives a HIGHER sensor value
# ============================================================

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Get the wheel motors.
left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))

# Get and enable the three ground sensors.
ground_sensors = []
for i in range(3):
    sensor = robot.getDevice("gs" + str(i))
    sensor.enable(timestep)
    ground_sensors.append(sensor)

# Speed settings.
BASE_SPEED = 2.2
TURN_SPEED = 1.8

# Sensor threshold.
# If the value is below this number, we treat it as black line.
LINE_THRESHOLD = 650

# Remember where the line was last seen.
last_seen = "center"


def set_speed(left_speed, right_speed):
    """Set the speed of the left and right wheels."""
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)


print("Line Following Demo started")

while robot.step(timestep) != -1:
    left_value = ground_sensors[0].getValue()
    center_value = ground_sensors[1].getValue()
    right_value = ground_sensors[2].getValue()

    # Black line = lower value.
    left_on_line = left_value < LINE_THRESHOLD
    center_on_line = center_value < LINE_THRESHOLD
    right_on_line = right_value < LINE_THRESHOLD

    if center_on_line:
        # The robot is centered on the line.
        set_speed(BASE_SPEED, BASE_SPEED)
        last_seen = "center"

    elif left_on_line:
        # The line is under the left sensor.
        # Turn left to bring the center sensor back to the line.
        set_speed(-TURN_SPEED, TURN_SPEED)
        last_seen = "left"

    elif right_on_line:
        # The line is under the right sensor.
        # Turn right to bring the center sensor back to the line.
        set_speed(TURN_SPEED, -TURN_SPEED)
        last_seen = "right"

    else:
        # The line is lost.
        # Search in the direction where the line was last seen.
        if last_seen == "left":
            set_speed(-TURN_SPEED, TURN_SPEED)
        elif last_seen == "right":
            set_speed(TURN_SPEED, -TURN_SPEED)
        else:
            set_speed(1.2, -1.2)
