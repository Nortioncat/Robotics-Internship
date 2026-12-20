import csv
import math
import statistics
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt

# ==========================================
# WEEK 02 - ENHANCED EXPERIMENTAL ANALYSIS
# ==========================================

project = Path(__file__).resolve().parents[1]

results = project / "results" / "enhanced"

output = (
    project / "results" / "graphs" / "enhanced"
)

output.mkdir(parents=True, exist_ok=True)

# ==========================================
# LOAD EXPERIMENTAL DATA
# ==========================================

def read_csv(path):

    with open(path, newline="") as file:
        return list(csv.DictReader(file))


summary = read_csv(
    results / "enhanced_test_results.csv"
)

convergence = read_csv(
    results / "convergence_data.csv"
)

verification = read_csv(
    results / "independent_verification.csv"
)

reachable = [
    row for row in summary
    if row["measured_error_m"] != ""
]

verified = [
    row for row in verification
    if row["verified_status"] in ("PASS", "FAIL")
]

if len(reachable) != 25:
    raise ValueError(
        "Expected 25 reachable-target records."
    )

if len(verified) != 25:
    raise ValueError(
        "Expected 25 verification records."
    )

groups = defaultdict(list)

for row in reachable:
    groups[row["test"]].append(row)

tests = sorted(groups)

for test in tests:
    groups[test].sort(
        key=lambda row: int(row["trial"])
    )

ordered = [
    row
    for test in tests
    for row in groups[test]
]

labels = [
    f"{row['test']}-{row['trial']}"
    for row in ordered
]

indices = list(range(len(ordered)))

plt.rcParams.update({
    "font.size": 11,
    "axes.titleweight": "bold",
    "axes.grid": True,
    "grid.alpha": 0.22,
    "figure.facecolor": "white",
    "axes.axisbelow": True
})


def save(filename):

    plt.tight_layout()

    plt.savefig(
        output / filename,
        dpi=300,
        bbox_inches="tight",
        facecolor="white"
    )

    plt.close()

    print(f"Created: {filename}")


def values(rows, field, scale=1):

    return [
        float(row[field]) * scale
        for row in rows
    ]


# ==========================================
# GRAPH 1 - ERROR CONVERGENCE
# ==========================================

plt.figure(figsize=(10, 6))

for test in tests:

    samples = [
        row for row in convergence
        if row["test"] == test
        and int(row["trial"]) == 1
    ]

    samples.sort(
        key=lambda row:
        float(row["elapsed_time_s"])
    )

    times = values(
        samples, "elapsed_time_s"
    )

    errors = values(
        samples, "measured_error_m", 1000
    )

    plt.plot(
        times,
        errors,
        linewidth=1.8,
        label=test
    )

plt.axhline(
    1.0,
    linestyle="--",
    color="red",
    label="1 mm tolerance"
)

plt.yscale("symlog", linthresh=0.0001)

plt.xlabel("Elapsed simulation time (s)")
plt.ylabel("Position error (mm)")

plt.title(
    "Cartesian Error Convergence - Trial 1"
)

plt.legend()

save("01_error_convergence.png")


# ==========================================
# GRAPH 2 - SIGNED COORDINATE ERRORS
# ==========================================

plt.figure(figsize=(12, 6))

for field, label, offset in [
    ("error_x_m", "X error", -0.25),
    ("error_y_m", "Y error", 0),
    ("error_z_m", "Z error", 0.25)
]:

    plt.bar(
        [i + offset for i in indices],
        values(ordered, field, 1e6),
        width=0.25,
        label=label
    )

plt.axhline(0, color="black", linewidth=0.8)

plt.xticks(
    indices, labels,
    rotation=60
)

plt.xlabel("Target and repetition")
plt.ylabel("Signed coordinate error (µm)")

plt.title(
    "Individual Cartesian Coordinate Errors"
)

plt.legend()

save("02_directional_errors.png")


# ==========================================
# GRAPH 3 - JOINT ANGLE ERRORS
# ==========================================

plt.figure(figsize=(12, 6))

plt.bar(
    [i - 0.18 for i in indices],
    values(ordered, "joint1_error_deg"),
    width=0.36,
    label="Shoulder joint"
)

plt.bar(
    [i + 0.18 for i in indices],
    values(ordered, "joint2_error_deg"),
    width=0.36,
    label="Elbow joint"
)

plt.axhline(0, color="black", linewidth=0.8)

plt.xticks(
    indices, labels,
    rotation=60
)

plt.xlabel("Target and repetition")
plt.ylabel("Signed joint angle error (degrees)")

plt.title(
    "Joint Positioning Errors Across 25 Trials"
)

plt.legend()

save("03_joint_angle_errors.png")


# ==========================================
# GRAPH 4 - POSITION ERROR DISTRIBUTION
# ==========================================

plt.figure(figsize=(9, 6))

errors = values(
    reachable,
    "measured_error_m",
    1e6
)

plt.hist(
    errors,
    bins=10,
    edgecolor="black",
    alpha=0.8
)

plt.axvline(
    statistics.mean(errors),
    linestyle="--",
    color="red",
    label=(
        f"Mean = "
        f"{statistics.mean(errors):.3f} µm"
    )
)

plt.xlabel("Positioning error (µm)")
plt.ylabel("Number of trials")

plt.title(
    "Distribution of Simulated Positioning Errors"
)

plt.legend()

save("04_error_distribution.png")


# ==========================================
# GRAPH 5 - PER-TARGET REPEATABILITY
# ==========================================

dispersions = []

for test in tests:

    rows = groups[test]

    positions = [
        tuple(
            float(row[f"supervisor_{axis}_m"])
            for axis in ("x", "y", "z")
        )
        for row in rows
    ]

    centroid = tuple(
        statistics.mean(
            p[i] for p in positions
        )
        for i in range(3)
    )

    deviations = [
        math.dist(p, centroid)
        for p in positions
    ]

    rms_dispersion = math.sqrt(
        statistics.mean(
            d**2 for d in deviations
        )
    )

    dispersions.append(
        rms_dispersion * 1e6
    )

plt.figure(figsize=(9, 6))

bars = plt.bar(tests, dispersions)

for bar, value in zip(bars, dispersions):

    plt.annotate(
        f"{value:.6f}",
        (
            bar.get_x() + bar.get_width()/2,
            bar.get_height()
        ),
        xytext=(0, 5),
        textcoords="offset points",
        ha="center"
    )

plt.ylim(
    0,
    max(dispersions) * 1.20
)

plt.xlabel("Experimental target")

plt.ylabel(
    "RMS dispersion around centroid (µm)"
)

plt.title(
    "Observed Simulation Repeatability"
)

save("05_repeatability_dispersion.png")


# ==========================================
# GRAPH 6 - REPEATABILITY SCATTER
# ==========================================

plt.figure(figsize=(9, 7))

for test in tests:

    rows = groups[test]

    dx = [
        (
            float(row["supervisor_x_m"])
            - float(row["target_x_m"])
        ) * 1e6
        for row in rows
    ]

    dy = [
        (
            float(row["supervisor_y_m"])
            - float(row["target_y_m"])
        ) * 1e6
        for row in rows
    ]

    plt.scatter(
        dx,
        dy,
        s=65,
        alpha=0.8,
        label=test
    )

plt.scatter(
    0, 0,
    marker="+",
    s=180,
    color="red",
    linewidths=2,
    label="Ideal target"
)

plt.axhline(0, color="gray", linewidth=0.8)
plt.axvline(0, color="gray", linewidth=0.8)

plt.gca().set_aspect(
    "equal",
    adjustable="datalim"
)

plt.xlabel("Measured X - target X (µm)")
plt.ylabel("Measured Y - target Y (µm)")

plt.title(
    "Target-Relative Repeatability Scatter"
)

plt.legend()

save("06_repeatability_scatter.png")


# ==========================================
# GRAPH 7 - SETTLING TIME
# ==========================================

plt.figure(figsize=(9, 6))

settling_data = [
    [
        float(row["settling_time_s"])
        for row in groups[test]
        if row["settling_time_s"] != ""
    ]
    for test in tests
]

plt.boxplot(
    settling_data,
    showmeans=True
)

plt.xticks(
    range(1, len(tests) + 1),
    tests
)

plt.xlabel("Experimental target")
plt.ylabel("Settling time (s)")

plt.title(
    "Settling Time Across Five Repetitions"
)

save("07_settling_time.png")


# ==========================================
# GRAPH 8 - FK AND SUPERVISOR DISCREPANCY
# ==========================================

plt.figure(figsize=(12, 6))

plt.bar(
    indices,
    values(
        ordered,
        "model_discrepancy_m",
        1e6
    )
)

plt.xticks(
    indices,
    labels,
    rotation=60
)

plt.xlabel("Target and repetition")

plt.ylabel(
    "FK-Supervisor discrepancy (µm)"
)

plt.title(
    "Mathematical Model vs Simulated Geometry"
)

save("08_model_discrepancy.png")


# ==========================================
# GRAPH 9 - BASELINE VS ENHANCED
# ==========================================

baseline_path = (
    project
    / "baseline_v1"
    / "kinematics_test_results_v1.csv"
)

baseline = read_csv(baseline_path)

baseline_errors = [
    float(row["Measured_Error_m"]) * 1e6
    for row in baseline
    if row.get("Status") == "PASS"
]

if not baseline_errors:

    raise ValueError(
        "No baseline PASS records found."
    )

enhanced_errors = values(
    reachable,
    "measured_error_m",
    1e6
)

def rmse(data):

    return math.sqrt(
        statistics.mean(x*x for x in data)
    )

metrics = [
    "Mean error",
    "Maximum error",
    "RMSE"
]

original = [
    statistics.mean(baseline_errors),
    max(baseline_errors),
    rmse(baseline_errors)
]

enhanced = [
    statistics.mean(enhanced_errors),
    max(enhanced_errors),
    rmse(enhanced_errors)
]

x = list(range(len(metrics)))

plt.figure(figsize=(9, 6))

plt.bar(
    [i - 0.18 for i in x],
    original,
    width=0.36,
    label="Baseline V1"
)

plt.bar(
    [i + 0.18 for i in x],
    enhanced,
    width=0.36,
    label="Enhanced V2"
)

plt.xticks(x, metrics)

plt.ylabel("Positioning error (µm)")

plt.title(
    "Baseline vs Enhanced Experimental Results"
)

plt.legend()

plt.figtext(
    0.5,
    0.015,
    "Different trial counts and settling criteria; "
    "not a controlled accuracy comparison.",
    ha="center",
    fontsize=9
)

plt.subplots_adjust(bottom=0.15)

save("09_baseline_vs_enhanced.png")


# ==========================================
# FINAL SUMMARY
# ==========================================

print()
print("=" * 55)
print("ENHANCED GRAPH GENERATION COMPLETED")
print("=" * 55)

print(f"Reachable trials: {len(reachable)}")
print(f"Convergence samples: {len(convergence)}")

print(
    f"Mean error: "
    f"{statistics.mean(enhanced_errors):.6f} µm"
)

print(
    f"RMSE: "
    f"{rmse(enhanced_errors):.6f} µm"
)

print(f"Output directory: {output}")

print()
print("Generated graphs:")

for path in sorted(output.glob("*.png")):
    print(path.name)
