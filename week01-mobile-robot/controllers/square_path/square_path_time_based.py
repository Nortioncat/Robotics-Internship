
from controller import Robot

robot = Robot()
timestep = int(robot.getBasicTimeStep())

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")

# Differential-drive motion
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))

SPEED = 3.0  # rad/s

# Initial estimates for e-puck geometry (metres)
WHEEL_RADIUS = 0.0205
AXLE_LENGTH = 0.052

SIDE_LENGTH = 0.25  # metres

def move(left_speed, right_speed, duration):
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)

    start = robot.getTime()
    while robot.getTime() - start < duration:
        if robot.step(timestep) == -1:
            return False
    return True

# Calculate movement durations
forward_time = SIDE_LENGTH / (WHEEL_RADIUS * SPEED)
turn_time = (
    (3.141592653589793 / 2) * AXLE_LENGTH
    / (2 * WHEEL_RADIUS * SPEED)
)

# Four sides and four 90-degree turns
for side in range(4):
    if not move(SPEED, SPEED, forward_time):
        break

    if not move(-SPEED, SPEED, turn_time):
        break

# Stop the robot
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

while robot.step(timestep) != -1:
    pass

