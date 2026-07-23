from controller import Robot, Keyboard

# ============================================================
# Basic Movement - Arrow Key Control Demo
# ============================================================
# Goal:
#   Control the e-puck robot manually using the keyboard arrows.
#
# Controls:
#   Up arrow     -> move forward
#   Down arrow   -> move backward
#   Left arrow   -> turn left
#   Right arrow  -> turn right
#   Space        -> stop
#
# Main idea:
#   The e-puck has two wheel motors.
#   - Same speed on both wheels      -> move straight
#   - Opposite wheel speeds          -> rotate in place
#   - Positive speed                 -> wheel moves forward
#   - Negative speed                 -> wheel moves backward
# ============================================================

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Enable keyboard input.
# Important: click the Webots 3D Simulation View before pressing keys.
keyboard = Keyboard()
keyboard.enable(timestep)

# Get the left and right wheel motors.
left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")

# Set motors to velocity control mode.
# Position = infinity means the wheels can rotate continuously.
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))

# Speed settings.
MOVE_SPEED = 3.0
TURN_SPEED = 2.0


def set_speed(left_speed, right_speed):
    """Set the speed of the left and right wheels."""
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)


print("Basic Movement Arrow Key Control started")
print("Controls: Up / Down / Left / Right arrows. Press SPACE to stop.")
print("Tip: click the 3D Simulation View first, then press the keys.")

while robot.step(timestep) != -1:
    # Read the current keyboard key.
    key = keyboard.getKey()

    # Default behavior: stop if no arrow key is pressed.
    left_speed = 0.0
    right_speed = 0.0

    if key == Keyboard.UP:
        # Move forward.
        left_speed = MOVE_SPEED
        right_speed = MOVE_SPEED

    elif key == Keyboard.DOWN:
        # Move backward.
        left_speed = -MOVE_SPEED
        right_speed = -MOVE_SPEED

    elif key == Keyboard.LEFT:
        # Turn left in place.
        left_speed = -TURN_SPEED
        right_speed = TURN_SPEED

    elif key == Keyboard.RIGHT:
        # Turn right in place.
        left_speed = TURN_SPEED
        right_speed = -TURN_SPEED

    elif key == ord(' '):
        # Stop.
        left_speed = 0.0
        right_speed = 0.0

    set_speed(left_speed, right_speed)
