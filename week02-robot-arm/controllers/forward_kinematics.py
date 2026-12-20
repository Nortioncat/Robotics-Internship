
import math

# Robot geometry (metres)
L1 = 0.20
L2 = 0.15

def forward_kinematics(theta1_deg, theta2_deg):
    # Convert degrees to radians
    theta1 = math.radians(theta1_deg)
    theta2 = math.radians(theta2_deg)

    # Calculate end-effector coordinates
    x = L1 * math.cos(theta1) + L2 * math.cos(theta1 + theta2)
    y = L1 * math.sin(theta1) + L2 * math.sin(theta1 + theta2)

    return x, y


# Test configuration
test_cases = [
    (0, 0),
    (90, 0),
    (0, 90),
    (30, 45)
]

for theta1, theta2 in test_cases:
    x, y = forward_kinematics(theta1, theta2)

    print(
        f"Angles: ({theta1}, {theta2}) | "
        f"Position: ({x:.4f}, {y:.4f}) m"
    )
