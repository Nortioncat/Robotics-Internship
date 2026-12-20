
import csv
import math
import statistics
from collections import defaultdict
from pathlib import Path

# ==========================================
# WEEK 02 - INDEPENDENT NUMERICAL VERIFICATION
# ==========================================

L1 = 0.20
L2 = 0.15

POSITION_TOLERANCE = 0.001
JOINT_TOLERANCE = 0.1
HOLD_TIME = 0.5
MAX_SETTLE_TIME = 10.0

NUMERICAL_TOLERANCE = 1e-9

project = Path(__file__).resolve().parents[1]
results = project / "results" / "enhanced"

summary_path = results / "enhanced_test_results.csv"
convergence_path = results / "convergence_data.csv"

output_path = results / "independent_verification.csv"
report_path = results / "verification_summary.txt"

# ==========================================
# READ ORIGINAL EXPERIMENTAL DATA
# ==========================================

with open(summary_path, newline="") as file:
    summary = list(csv.DictReader(file))

with open(convergence_path, newline="") as file:
    convergence = list(csv.DictReader(file))

messages = []
issues = []

def log(message=""):
    print(message)
    messages.append(str(message))


def check(label, actual, expected):

    if not math.isclose(
        actual,
        expected,
        rel_tol=0.0,
        abs_tol=NUMERICAL_TOLERANCE
    ):
        issues.append(
            f"{label}: recorded={actual}, "
            f"recalculated={expected}"
        )


# ==========================================
# INDEPENDENT KINEMATIC CALCULATIONS
# ==========================================

def recalculate(row):

    tx = float(row["target_x_m"])
    ty = float(row["target_y_m"])

    q1 = math.radians(
        float(row["actual_joint1_deg"])
    )

    q2 = math.radians(
        float(row["actual_joint2_deg"])
    )

    # Calculate elbow coordinates separately

    elbow_x = L1 * math.cos(q1)
    elbow_y = L1 * math.sin(q1)

    # Calculate end-effector coordinates

    fk_x = elbow_x + L2 * math.cos(q1 + q2)
    fk_y = elbow_y + L2 * math.sin(q1 + q2)

    mx = float(row["supervisor_x_m"])
    my = float(row["supervisor_y_m"])
    mz = float(row["supervisor_z_m"])

    ex = tx - mx
    ey = ty - my
    ez = -mz

    j1_error = (
        float(row["target_joint1_deg"])
        - float(row["actual_joint1_deg"])
    )

    j2_error = (
        float(row["target_joint2_deg"])
        - float(row["actual_joint2_deg"])
    )

    fk_error = math.dist(
        (tx, ty),
        (fk_x, fk_y)
    )

    measured_error = math.dist(
        (tx, ty, 0.0),
        (mx, my, mz)
    )

    model_error = math.dist(
        (fk_x, fk_y, 0.0),
        (mx, my, mz)
    )

    return {
        "fk_x_m": fk_x,
        "fk_y_m": fk_y,

        "error_x_m": ex,
        "error_y_m": ey,
        "error_z_m": ez,

        "joint1_error_deg": j1_error,
        "joint2_error_deg": j2_error,

        "fk_error_m": fk_error,
        "measured_error_m": measured_error,
        "model_discrepancy_m": model_error
    }


def within_tolerance(data):

    return (
        data["fk_error_m"] < POSITION_TOLERANCE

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
# VERIFY TIME-SERIES MEASUREMENTS
# ==========================================

histories = defaultdict(list)

for row in convergence:

    key = (row["test"], row["trial"])

    calculated = recalculate(row)

    for field, value in calculated.items():

        check(
            f"{key}, time={row['elapsed_time_s']}, "
            f"{field}",
            float(row[field]),
            value
        )

    histories[key].append(
        (
            float(row["elapsed_time_s"]),
            calculated,
            row
        )
    )


# ==========================================
# VERIFY FINAL RESULTS
# ==========================================

verified = []
groups = defaultdict(list)

passed = 0
failed = 0
rejected = 0

expected_keys = {
    (f"T{target}", str(trial))
    for target in range(1, 6)
    for trial in range(1, 6)
}

expected_keys.add(("T6", "1"))

actual_keys = [
    (row["test"], row["trial"])
    for row in summary
]

if (
    len(actual_keys) != 26
    or set(actual_keys) != expected_keys
):
    issues.append(
        "Missing, duplicate or unexpected trial records"
    )

log("=" * 60)
log("WEEK 02 - INDEPENDENT VERIFICATION")
log("=" * 60)

for row in summary:

    test = row["test"]
    trial = row["trial"]
    key = (test, trial)

    tx = float(row["target_x_m"])
    ty = float(row["target_y_m"])

    radius = math.hypot(tx, ty)

    reachable = (
        abs(L1 - L2) - NUMERICAL_TOLERANCE
        <= radius
        <= L1 + L2 + NUMERICAL_TOLERANCE
    )

    if not reachable:

        status = "REJECTED"
        rejected += 1

        if row["status"] != status:
            issues.append(f"{key}: rejection mismatch")

        verified.append({
            "test": test,
            "trial": trial,
            "verified_status": status
        })

        log(f"{test} | Trial {trial}: REJECTED")
        continue

    calculated = recalculate(row)

    for field, value in calculated.items():

        check(
            f"{key}: {field}",
            float(row[field]),
            value
        )

    # Independently verify target joint angles

    c = (
        tx * tx + ty * ty
        - L1 * L1 - L2 * L2
    ) / (2 * L1 * L2)

    c = max(-1.0, min(1.0, c))

    desired_q2 = math.acos(c)

    desired_q1 = math.atan2(ty, tx) - math.atan2(
        L2 * math.sin(desired_q2),
        L1 + L2 * math.cos(desired_q2)
    )

    check(
        f"{key}: target joint 1",
        float(row["target_joint1_deg"]),
        math.degrees(desired_q1)
    )

    check(
        f"{key}: target joint 2",
        float(row["target_joint2_deg"]),
        math.degrees(desired_q2)
    )

    # Verify convergence and settling duration

    samples = histories.get(key, [])

    stable_since = None
    settling_time = None

    if not samples:
        issues.append(f"{key}: missing convergence data")

    for time_s, sample, original in samples:

        # Initial sample precedes movement

        if time_s == 0.0:
            continue

        if within_tolerance(sample):

            if stable_since is None:
                stable_since = time_s

            if time_s - stable_since >= HOLD_TIME:

                settling_time = stable_since
                break

        else:
            stable_since = None

    status = "FAIL"

    if samples:

        final_time, final_sample, final_row = samples[-1]

        check(
            f"{key}: elapsed time",
            float(row["elapsed_time_s"]),
            final_time
        )

        check(
            f"{key}: initial error",
            float(row["initial_error_m"]),
            samples[0][1]["measured_error_m"]
        )

        for field in calculated:

            check(
                f"{key}: final sample {field}",
                calculated[field],
                final_sample[field]
            )

        if (
            settling_time is not None
            and within_tolerance(calculated)
            and final_time <= MAX_SETTLE_TIME
        ):
            status = "PASS"

            check(
                f"{key}: settling time",
                float(row["settling_time_s"]),
                settling_time
            )

    if status != row["status"]:
        issues.append(f"{key}: status mismatch")

    if status == "PASS":
        passed += 1
    else:
        failed += 1

    measured_error = calculated[
        "measured_error_m"
    ]

    verified.append({
        "test": test,
        "trial": trial,
        **calculated,
        "verified_status": status
    })

    groups[test].append({
        **calculated,

        "position": (
            float(row["supervisor_x_m"]),
            float(row["supervisor_y_m"]),
            float(row["supervisor_z_m"])
        ),

        "settling_time": settling_time
    })

    log(
        f"{test} | Trial {trial} | "
        f"Error: {measured_error * 1000:.9f} mm | "
        f"{status}"
    )


# ==========================================
# STATISTICAL ANALYSIS
# ==========================================

def rmse(values):

    return math.sqrt(
        statistics.mean(
            value ** 2 for value in values
        )
    )


all_trials = [
    item
    for group in groups.values()
    for item in group
]

errors = [
    item["measured_error_m"]
    for item in all_trials
]

log()
log("=" * 60)
log("OVERALL STATISTICAL ANALYSIS")
log("=" * 60)

log(f"Summary records: {len(summary)}")
log(f"Convergence records: {len(convergence)}")
log(f"Passed: {passed}")
log(f"Failed: {failed}")
log(f"Rejected: {rejected}")

log(
    f"Numerical verification discrepancies: "
    f"{len(issues)}"
)

if errors:

    log(
        f"Mean measured error: "
        f"{statistics.mean(errors) * 1000:.9f} mm"
    )

    log(
        f"Maximum measured error: "
        f"{max(errors) * 1000:.9f} mm"
    )

    log(
        f"Minimum measured error: "
        f"{min(errors) * 1000:.9f} mm"
    )

    log(
        f"RMSE: "
        f"{rmse(errors) * 1000:.9f} mm"
    )

    if len(errors) > 1:

        log(
            f"Sample standard deviation: "
            f"{statistics.stdev(errors) * 1000:.9f} mm"
        )

    for axis in ["x", "y", "z"]:

        values = [
            item[f"error_{axis}_m"]
            for item in all_trials
        ]

        log(
            f"{axis.upper()} signed mean error: "
            f"{statistics.mean(values) * 1000:.9f} mm"
        )

    for joint in [1, 2]:

        values = [
            abs(item[f"joint{joint}_error_deg"])
            for item in all_trials
        ]

        log(
            f"Joint {joint} mean absolute error: "
            f"{statistics.mean(values):.9f} deg"
        )


# ==========================================
# REPEATABILITY ANALYSIS
# ==========================================

log()
log("=" * 60)
log("PER-TARGET REPEATABILITY")
log("=" * 60)

for test, items in sorted(groups.items()):

    positions = [
        item["position"]
        for item in items
    ]

    centroid = tuple(
        statistics.mean(p[i] for p in positions)
        for i in range(3)
    )

    deviations = [
        math.dist(position, centroid)
        for position in positions
    ]

    target_errors = [
        item["measured_error_m"]
        for item in items
    ]

    settling_times = [
        item["settling_time"]
        for item in items
        if item["settling_time"] is not None
    ]

    log()
    log(f"TARGET {test}")

    log(f"Trials: {len(items)}")

    log(
        f"Mean positioning error: "
        f"{statistics.mean(target_errors)*1000:.9f} mm"
    )

    log(
        f"RMS dispersion around centroid: "
        f"{rmse(deviations)*1000:.9f} mm"
    )

    log(
        f"Maximum dispersion around centroid: "
        f"{max(deviations)*1000:.9f} mm"
    )

    if settling_times:

        log(
            f"Mean settling time: "
            f"{statistics.mean(settling_times):.3f} s"
        )


# ==========================================
# EXPORT VERIFICATION RESULTS
# ==========================================

fields = [
    "test",
    "trial",
    "fk_x_m",
    "fk_y_m",
    "error_x_m",
    "error_y_m",
    "error_z_m",
    "joint1_error_deg",
    "joint2_error_deg",
    "fk_error_m",
    "measured_error_m",
    "model_discrepancy_m",
    "verified_status"
]

with open(output_path, "w", newline="") as file:

    writer = csv.DictWriter(
        file,
        fieldnames=fields
    )

    writer.writeheader()
    writer.writerows(verified)

log()
log("=" * 60)

if issues:

    log("VERIFICATION DISCREPANCIES DETECTED")

    for issue in issues:
        log(issue)

else:

    log("INDEPENDENT NUMERICAL VERIFICATION PASSED")
    log("Recorded and recalculated values agree.")

log("=" * 60)
log(f"Verification CSV: {output_path}")
log(f"Statistical report: {report_path}")

report_path.write_text(
    "\n".join(messages),
    encoding="utf-8"
)

