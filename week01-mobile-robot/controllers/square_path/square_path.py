
from controller import Robot
import math

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Motors
left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")

# Wheel encoders
left_encoder = robot.getDevice("left wheel sensor")
right_encoder = robot.getDevice("right wheel sensor")

left_encoder.enable(timestep)
right_encoder.enable(timestep)

# E-puck parameters (initial estimates)
WHEEL_RADIUS = 0.0205
AXLE_LENGTH = 0.0585
SIDE_LENGTH = 0.25

SPEED = 3.0
TOLERANCE = 0.02

# Initialize motors
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

# Obtain initial sensor readings
if robot.step(timestep) == -1:
    raise SystemExit

def stop():
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)

def move_wheels(left_rotation, right_rotation):
    # Target wheel rotations are relative to current readings.
    left_target = left_encoder.getValue() + left_rotation
    right_target = right_encoder.getValue() + right_rotation

    while robot.step(timestep) != -1:
        left_error = left_target - left_encoder.getValue()
        right_error = right_target - right_encoder.getValue()

        # Reduce speed close to the target.
        left_speed = max(-SPEED, min(SPEED, 4.0 * left_error))
        right_speed = max(-SPEED, min(SPEED, 4.0 * right_error))

        if abs(left_error) < TOLERANCE:
            left_speed = 0.0

        if abs(right_error) < TOLERANCE:
            right_speed = 0.0

        left_motor.setVelocity(left_speed)
        right_motor.setVelocity(right_speed)

        if (abs(left_error) < TOLERANCE and
                abs(right_error) < TOLERANCE):
            stop()
            return True

    stop()
    return False

# Calculate wheel rotation targets
forward_rotation = SIDE_LENGTH / WHEEL_RADIUS
turn_rotation = math.pi * AXLE_LENGTH / (4 * WHEEL_RADIUS)

# Execute four sides of a square

# Execute four sides of the square
for side in range(4):
    print(f"Starting side {side + 1}")

    # Move forward 0.25 metres
    if not move_wheels(forward_rotation, forward_rotation):
        break

    # Turn 90 degrees
    if not move_wheels(-turn_rotation, turn_rotation):
        break

stop()
print("Square path completed")


while robot.step(timestep) != -1:
    pass

