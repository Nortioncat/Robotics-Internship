
import math

# Robot link lengths (metres)
L1 = 0.20
L2 = 0.15

def inverse_kinematics(x, y):

    # Calculate squared distance from base
    r_squared = x**2 + y**2

    # Calculate cos(theta2)
    cos_theta2 = (
        r_squared - L1**2 - L2**2
    ) / (2 * L1 * L2)

    # Check whether target is reachable
    if cos_theta2 < -1 or cos_theta2 > 1:
        raise ValueError("Target position is unreachable")

    # Calculate second joint angle
    theta2 = math.acos(cos_theta2)

    # Calculate first joint angle
    theta1 = math.atan2(y, x) - math.atan2(
        L2 * math.sin(theta2),
        L1 + L2 * math.cos(theta2)
    )

    # Convert radians to degrees
    theta1_deg = math.degrees(theta1)
    theta2_deg = math.degrees(theta2)

    return theta1_deg, theta2_deg


# Target position
target_x = 0.21202794
target_y = 0.24488887

theta1, theta2 = inverse_kinematics(
    target_x, target_y
)

print("Target X:", target_x)
print("Target Y:", target_y)

print(f"Joint 1 angle: {theta1:.2f} degrees")
print(f"Joint 2 angle: {theta2:.2f} degrees")
