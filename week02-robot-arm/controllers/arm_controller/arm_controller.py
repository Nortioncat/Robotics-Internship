from controller import Supervisor
import math
import csv
from pathlib import Path

# ==========================================
# WEEK 02 - ENHANCED EXPERIMENTAL VALIDATION
# ==========================================

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())

# Robot specifications
L1 = 0.20
L2 = 0.15

# Experimental acceptance criteria
POSITION_TOLERANCE = 0.001
JOINT_TOLERANCE = 0.1
HOLD_TIME = 0.5
MAX_SETTLE_TIME = 10.0
REPETITIONS = 5

# ==========================================
# FORWARD KINEMATICS
# ==========================================

def forward_kinematics(q1, q2):

    x = (
        L1 * math.cos(q1)
        + L2 * math.cos(q1 + q2)
    )

    y = (
        L1 * math.sin(q1)
        + L2 * math.sin(q1 + q2)
    )

    return x, y


# ==========================================
# INVERSE KINEMATICS
# ==========================================

def inverse_kinematics(x, y):

    c = (
        x*x + y*y - L1*L1 - L2*L2
    ) / (2 * L1 * L2)

    if c < -1.0 - 1e-9 or c > 1.0 + 1e-9:
        return None

    c = max(-1.0, min(1.0, c))

    q2 = math.acos(c)

    q1 = math.atan2(y, x) - math.atan2(
        L2 * math.sin(q2),
        L1 + L2 * math.cos(q2)
    )

    return q1, q2


# ==========================================
# MOTOR AND SENSOR INITIALIZATION
# ==========================================

motor1 = robot.getDevice("joint1_motor")
motor2 = robot.getDevice("joint2_motor")

sensor1 = robot.getDevice("joint1_sensor")
sensor2 = robot.getDevice("joint2_sensor")

motor1.setVelocity(1.0)
motor2.setVelocity(1.0)

sensor1.enable(timestep)
sensor2.enable(timestep)

shoulder = robot.getFromDef("SHOULDER")
tip = robot.getFromDef("END_EFFECTOR")

if shoulder is None or tip is None:
    raise RuntimeError(
        "Supervisor reference nodes not found"
    )


# ==========================================
# EXPERIMENTAL TARGETS
# ==========================================

targets = [
    ("T1", 0.25, 0.20),
    ("T2", 0.20, 0.25),
    ("T3", 0.15, 0.25),
    ("T4", 0.30, 0.10),
    ("T5", 0.35, 0.00)
]

unreachable_target = ("T6", 0.40, 0.20)

# ==========================================
# OUTPUT DIRECTORY
# ==========================================

project_dir = Path(__file__).resolve().parents[2]

output_dir = (
    project_dir / "results" / "enhanced"
)

output_dir.mkdir(
    parents=True,
    exist_ok=True
)

summary_path = (
    output_dir / "enhanced_test_results.csv"
)

convergence_path = (
    output_dir / "convergence_data.csv"
)


# ==========================================
# DATA MEASUREMENT
# ==========================================

def measure(target_x, target_y, q1, q2):

    actual_q1 = sensor1.getValue()
    actual_q2 = sensor2.getValue()

    fk_x, fk_y = forward_kinematics(
        actual_q1, actual_q2
    )

    base_position = shoulder.getPosition()
    tip_position = tip.getPosition()

    # Shoulder-relative Cartesian position

    mx = tip_position[0] - base_position[0]
    my = tip_position[1] - base_position[1]
    mz = tip_position[2] - base_position[2]

    # Individual signed coordinate errors

    error_x = target_x - mx
    error_y = target_y - my
    error_z = -mz

    # Joint errors in degrees

    joint_error1 = math.degrees(
        q1 - actual_q1
    )

    joint_error2 = math.degrees(
        q2 - actual_q2
    )

    # Forward kinematics error

    fk_error = math.hypot(
        target_x - fk_x,
        target_y - fk_y
    )

    # Supervisor positioning error

    measured_error = math.sqrt(
        error_x**2
        + error_y**2
        + error_z**2
    )

    # Mathematical model discrepancy

    model_error = math.sqrt(
        (fk_x - mx)**2
        + (fk_y - my)**2
        + mz**2
    )

    return {
        "actual_joint1_deg":
            math.degrees(actual_q1),

        "actual_joint2_deg":
            math.degrees(actual_q2),

        "fk_x_m": fk_x,
        "fk_y_m": fk_y,

        "supervisor_x_m": mx,
        "supervisor_y_m": my,
        "supervisor_z_m": mz,

        "error_x_m": error_x,
        "error_y_m": error_y,
        "error_z_m": error_z,

        "joint1_error_deg": joint_error1,
        "joint2_error_deg": joint_error2,

        "fk_error_m": fk_error,
        "measured_error_m": measured_error,
        "model_discrepancy_m": model_error
    }


def within_tolerance(data):

    return (
        data["fk_error_m"]
        < POSITION_TOLERANCE

        and data["measured_error_m"]
        < POSITION_TOLERANCE

        and data["model_discrepancy_m"]
        < POSITION_TOLERANCE

        and abs(data["joint1_error_deg"])
        < JOINT_TOLERANCE

        and abs(data["joint2_error_deg"])
        < JOINT_TOLERANCE
    )


# ==========================================
# CSV COLUMN DEFINITIONS
# ==========================================

measurement_fields = [
    "actual_joint1_deg",
    "actual_joint2_deg",
    "fk_x_m",
    "fk_y_m",
    "supervisor_x_m",
    "supervisor_y_m",
    "supervisor_z_m",
    "error_x_m",
    "error_y_m",
    "error_z_m",
    "joint1_error_deg",
    "joint2_error_deg",
    "fk_error_m",
    "measured_error_m",
    "model_discrepancy_m"
]

target_fields = [
    "test",
    "trial",
    "target_x_m",
    "target_y_m",
    "target_joint1_deg",
    "target_joint2_deg",
    "start_joint1_deg",
    "start_joint2_deg"
]

summary_fields = (
    target_fields
    + measurement_fields
    + [
        "settling_time_s",
        "elapsed_time_s",
        "initial_error_m",
        "error_reduction_percent",
        "status"
    ]
)

convergence_fields = (
    target_fields
    + ["elapsed_time_s"]
    + measurement_fields
)


# ==========================================
# BEGIN EXPERIMENTS
# ==========================================

if robot.step(timestep) == -1:
    raise SystemExit

print("=" * 55)
print("WEEK 02 - ENHANCED KINEMATICS VALIDATION")
print("=" * 55)
print("Reachable trials: 25")
print("Unreachable tests: 1")
print("Position tolerance: 1 mm")
print("Joint tolerance: 0.1 degrees")
print("Required stable duration: 0.5 seconds")
print("=" * 55)

passed = 0
failed = 0
rejected = 0

with open(
    summary_path, "w", newline=""
) as summary_file, open(
    convergence_path, "w", newline=""
) as convergence_file:

    summary_writer = csv.DictWriter(
        summary_file,
        fieldnames=summary_fields
    )

    convergence_writer = csv.DictWriter(
        convergence_file,
        fieldnames=convergence_fields
    )

    summary_writer.writeheader()
    convergence_writer.writeheader()

    for trial in range(1, REPETITIONS + 1):

        print(f"\nREPETITION {trial}/{REPETITIONS}")

        # Rotate the target sequence between rounds.
        # This varies the preceding configurations.

        offset = (trial - 1) % len(targets)

        ordered_targets = (
            targets[offset:]
            + targets[:offset]
        )

        for test_id, tx, ty in ordered_targets:

            q1, q2 = inverse_kinematics(tx, ty)

            print(
                f"\nTEST {test_id} | TRIAL {trial}"
            )

            print(
                f"Target: ({tx:.3f}, {ty:.3f}) m"
            )

            initial = measure(tx, ty, q1, q2)

            target_data = {
                "test": test_id,
                "trial": trial,
                "target_x_m": tx,
                "target_y_m": ty,

                "target_joint1_deg":
                    math.degrees(q1),

                "target_joint2_deg":
                    math.degrees(q2),

                "start_joint1_deg":
                    initial["actual_joint1_deg"],

                "start_joint2_deg":
                    initial["actual_joint2_deg"]
            }

            initial_error = initial[
                "measured_error_m"
            ]

            motor1.setPosition(q1)
            motor2.setPosition(q2)

            start_time = robot.getTime()

            stable_since = None
            settling_time = None
            status = "FAIL"

            data = initial
            elapsed = 0.0

            # Record initial measurement

            convergence_writer.writerow({
                **target_data,
                "elapsed_time_s": 0.0,
                **initial
            })

            # Monitor movement continuously

            while True:

                if robot.step(timestep) == -1:
                    raise SystemExit

                elapsed = (
                    robot.getTime() - start_time
                )

                data = measure(tx, ty, q1, q2)

                convergence_writer.writerow({
                    **target_data,
                    "elapsed_time_s": elapsed,
                    **data
                })

                # Continuous tolerance verification

                if within_tolerance(data):

                    if stable_since is None:
                        stable_since = elapsed

                    if (
                        elapsed - stable_since
                        >= HOLD_TIME
                    ):
                        settling_time = stable_since
                        status = "PASS"
                        break

                else:
                    stable_since = None

                if elapsed >= MAX_SETTLE_TIME:
                    break

            final_error = data["measured_error_m"]

            if initial_error > 1e-12:

                reduction = (
                    (initial_error - final_error)
                    / initial_error
                ) * 100

            else:
                reduction = ""

            summary_writer.writerow({
                **target_data,
                **data,

                "settling_time_s":
                    settling_time
                    if settling_time is not None
                    else "",

                "elapsed_time_s": elapsed,

                "initial_error_m":
                    initial_error,

                "error_reduction_percent":
                    reduction,

                "status": status
            })

            summary_file.flush()
            convergence_file.flush()

            if status == "PASS":
                passed += 1
            else:
                failed += 1

            # Console summary

            print(
                f"X error: "
                f"{data['error_x_m'] * 1000:.6f} mm"
            )

            print(
                f"Y error: "
                f"{data['error_y_m'] * 1000:.6f} mm"
            )

            print(
                f"Z error: "
                f"{data['error_z_m'] * 1000:.6f} mm"
            )

            print(
                f"Joint 1 error: "
                f"{data['joint1_error_deg']:.6f} deg"
            )

            print(
                f"Joint 2 error: "
                f"{data['joint2_error_deg']:.6f} deg"
            )

            print(
                f"FK error: "
                f"{data['fk_error_m'] * 1000:.6f} mm"
            )

            print(
                f"Supervisor error: "
                f"{final_error * 1000:.6f} mm"
            )

            print(
                f"Model discrepancy: "
                f"{data['model_discrepancy_m'] * 1000:.6f} mm"
            )

            print(
                f"Elapsed time: {elapsed:.3f} s"
            )

            if settling_time is not None:
                print(
                    f"Settling time: "
                    f"{settling_time:.3f} s"
                )
            else:
                print("Settling timeout")

            print(f"RESULT: {status}")
            print("-" * 45)

    # ======================================
    # UNREACHABLE TARGET VALIDATION
    # ======================================

    test_id, tx, ty = unreachable_target

    print(f"\nTEST {test_id} - REACHABILITY")

    solution = inverse_kinematics(tx, ty)

    if solution is None:
        status = "REJECTED"
        rejected += 1
    else:
        status = "FAIL"
        failed += 1

    summary_writer.writerow({
        "test": test_id,
        "trial": 1,
        "target_x_m": tx,
        "target_y_m": ty,
        "status": status
    })

    print(f"Target: ({tx}, {ty}) m")
    print(f"RESULT: {status}")


# ==========================================
# FINAL EXPERIMENT SUMMARY
# ==========================================

print("\n" + "=" * 55)
print("ENHANCED EXPERIMENTS COMPLETED")
print("=" * 55)

print(f"Passed: {passed}")
print(f"Failed: {failed}")
print(f"Rejected: {rejected}")

print(
    f"Reachable-target success rate: "
    f"{passed / 25 * 100:.2f}%"
)

print(f"Summary CSV: {summary_path}")
print(f"Convergence CSV: {convergence_path}")

print("=" * 55)

# Keep simulation controller active

while robot.step(timestep) != -1:
    pass
