from controller import Supervisor
import math
import csv
from pathlib import Path

# Initialize Webots
robot = Supervisor()
timestep = int(robot.getBasicTimeStep())

# Robot specifications
L1 = 0.20
L2 = 0.15
TOLERANCE = 0.001
SETTLE_TIME = 3.0

# Forward kinematics
def forward_kinematics(theta1, theta2):
    x = L1 * math.cos(theta1) + \
        L2 * math.cos(theta1 + theta2)

    y = L1 * math.sin(theta1) + \
        L2 * math.sin(theta1 + theta2)

    return x, y


# Inverse kinematics
def inverse_kinematics(x, y):
    c = (x*x + y*y - L1*L1 - L2*L2) / (2*L1*L2)

    if c < -1 - 1e-9 or c > 1 + 1e-9:
        return None

    c = max(-1.0, min(1.0, c))

    theta2 = math.acos(c)

    theta1 = math.atan2(y, x) - math.atan2(
        L2 * math.sin(theta2),
        L1 + L2 * math.cos(theta2)
    )

    return theta1, theta2


# Motor initialization
motor1 = robot.getDevice("joint1_motor")
motor2 = robot.getDevice("joint2_motor")

motor1.setVelocity(1.0)
motor2.setVelocity(1.0)

# Sensor initialization
sensor1 = robot.getDevice("joint1_sensor")
sensor2 = robot.getDevice("joint2_sensor")

sensor1.enable(timestep)
sensor2.enable(timestep)

# Supervisor references
shoulder = robot.getFromDef("SHOULDER")
end_effector = robot.getFromDef("END_EFFECTOR")

if shoulder is None or end_effector is None:
    raise RuntimeError("Reference nodes not found")

# Experimental target positions
targets = [
    ("T1", 0.25, 0.20),
    ("T2", 0.20, 0.25),
    ("T3", 0.15, 0.25),
    ("T4", 0.30, 0.10),
    ("T5", 0.35, 0.00),
    ("T6", 0.40, 0.20)
]

# Output directory
project_dir = Path(__file__).resolve().parents[2]
results_dir = project_dir / "results"
results_dir.mkdir(exist_ok=True)

csv_path = results_dir / "kinematics_test_results.csv"

headers = [
    "Test",
    "Target_X_m",
    "Target_Y_m",
    "Target_Joint1_deg",
    "Target_Joint2_deg",
    "Actual_Joint1_deg",
    "Actual_Joint2_deg",
    "FK_X_m",
    "FK_Y_m",
    "Supervisor_X_m",
    "Supervisor_Y_m",
    "Supervisor_Z_m",
    "FK_Error_m",
    "Measured_Error_m",
    "Status"
]

print("=" * 45)
print("AUTOMATED KINEMATICS VALIDATION")
print("=" * 45)

with open(csv_path, "w", newline="") as file:

    writer = csv.writer(file)
    writer.writerow(headers)

    for test_id, target_x, target_y in targets:

        print(f"\nTEST: {test_id}")
        print(f"Target: ({target_x}, {target_y}) m")

        solution = inverse_kinematics(
            target_x, target_y
        )

        # Reject unreachable targets
        if solution is None:

            print("UNREACHABLE TARGET - REJECTED")

            writer.writerow(
                [test_id, target_x, target_y]
                + [""] * 11
                + ["REJECTED"]
            )

            file.flush()
            continue

        theta1, theta2 = solution

        # Command the joint motors
        motor1.setPosition(theta1)
        motor2.setPosition(theta2)

        # Allow the arm to settle
        start_time = robot.getTime()

        while robot.getTime() - start_time < SETTLE_TIME:
            if robot.step(timestep) == -1:
                raise SystemExit

        # Read measured joint angles
        actual_theta1 = sensor1.getValue()
        actual_theta2 = sensor2.getValue()

        # Forward kinematics estimate
        fk_x, fk_y = forward_kinematics(
            actual_theta1, actual_theta2
        )

        fk_error = math.hypot(
            target_x - fk_x,
            target_y - fk_y
        )

        # Independent Supervisor measurement
        base = shoulder.getPosition()
        tip = end_effector.getPosition()

        measured_x = tip[0] - base[0]
        measured_y = tip[1] - base[1]
        measured_z = tip[2] - base[2]

        measured_error = math.sqrt(
            (target_x - measured_x)**2 +
            (target_y - measured_y)**2 +
            measured_z**2
        )

        # Determine test status
        if (
            fk_error < TOLERANCE
            and measured_error < TOLERANCE
        ):
            status = "PASS"
        else:
            status = "FAIL"

        # Display experimental results
        print(
            f"Joint 1: {math.degrees(actual_theta1):.2f} deg"
        )
        print(
            f"Joint 2: {math.degrees(actual_theta2):.2f} deg"
        )
        print(f"FK: ({fk_x:.6f}, {fk_y:.6f}) m")

        print(
            f"Supervisor: "
            f"({measured_x:.6f}, {measured_y:.6f}) m"
        )

        print(f"FK error: {fk_error:.6f} m")
        print(f"Measured error: {measured_error:.6f} m")
        print(f"RESULT: {status}")

        # Save experimental data
        writer.writerow([
            test_id,
            target_x,
            target_y,
            math.degrees(theta1),
            math.degrees(theta2),
            math.degrees(actual_theta1),
            math.degrees(actual_theta2),
            fk_x,
            fk_y,
            measured_x,
            measured_y,
            measured_z,
            fk_error,
            measured_error,
            status
        ])

        file.flush()

print("\n" + "=" * 45)
print("ALL EXPERIMENTAL TESTS COMPLETED")
print(f"Results saved to: {csv_path}")
print("=" * 45)

# Keep the controller active
while robot.step(timestep) != -1:
    pass
