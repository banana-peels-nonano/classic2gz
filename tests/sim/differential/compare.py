"""Compare what ROS saw from Gazebo Classic with what it saw from the migrated files in the new Gazebo.

    python3 compare.py RESULTS_DIR

RESULTS_DIR holds classic_<scenario>.json and new_<scenario>.json from measure.py, and report_drive.txt /
report_sensors.txt, the output of `classic2gz migrate` on each world. Every measured value ends up as

    SAME         equal (exactly, or within the tolerance stated in TOLERANCE)
    INFO         printed for reading, not compared (see INFO)
    EXPECTED     different, and the migration report announces it: the note's code must be in the report
    UNEXPLAINED  anything else

Exits 1 if anything is UNEXPLAINED or a promised note is missing from the report.
"""
import json
import sys
from pathlib import Path

SCENARIOS = {"straight": "drive", "turn": "drive", "sensors": "sensors"}

# Differences the migration report must announce: field -> (why, code of the note that says so).
EXPECTED = {
    "pose_covariance_diag": ("the new diff drive publishes zero covariance", "plugin.diff_drive.covariance"),
    "twist_covariance_diag": ("the new diff drive publishes zero covariance", "plugin.diff_drive.covariance"),
    "js_fields": ("joint states now carry effort", "plugin.joint_state_publisher.effort"),
    "cloud.width": ("every ray is kept; Classic dropped rays that hit nothing", "plugin.ray_sensor.point_cloud"),
    "cloud.dense": ("missed rays are kept as non-finite points", "plugin.ray_sensor.point_cloud"),
    "cloud.fields": ("a 'ring' field is added", "plugin.ray_sensor.point_cloud"),
    "cloud.point_step": ("points are wider", "plugin.ray_sensor.point_cloud"),
    "camera_info.k": ("the principal point moves half a pixel", "plugin.camera.camera_info"),
}

# Absolute tolerances for physical quantities. Anything not listed must match exactly.
TOLERANCE = {
    # Metres between the pose and the forward speed integrated from 20 Hz messages: 1.5 % of the 1.35 m drive.
    # Classic integrates its wheels every physics step, so integrating its jittery 20 Hz snapshots while it
    # spins on the spot leaves 2.3 to 3.1 mm (11 runs, 3-4 Dec 2026); a pose in the wrong frame would be
    # tens of centimetres off.
    "odom_drift": 0.02,
    "heading_drift": 0.005,     # radians between the heading and the integrated turn rate
    "cruise_vx": 0.005,         # m/s, settled while commanded
    "cruise_wz": 0.005,         # rad/s, settled while commanded
    "accel_range": 0.05,        # Classic shows up to 0.01 m/s^2 of jitter while turning on the spot
    "steepest_spin_step": 0.2,  # driving straight: both near zero
    "odom_rate": 0.1, "js_rate": 0.1, "imu.rate": 0.1, "scan.rate": 0.1, "image.rate": 0.1,
    "imu.acc_z": 0.01, "imu.q": 0.001, "scan.r30": 0.005,
}

# Reported for reading, never compared: how far and how much a robot turned in total depends on how long this
# test's own command took to reach the simulator. In CI run #7 (4 Dec 2026) Classic got the stop command one
# 20 Hz period late and drove 15 mm further at the same 0.300 m/s; that is the test harness, not the migration.
INFO = {"final_xy", "final_yaw", "vx_integral", "wz_integral"}

# Odometry arrives every 0.05 s. With the turning limit migrate writes (2 x 1.0 / 0.3 m = 6.67 rad/s^2) the
# ramp to 0.5 rad/s takes 0.075 s, so depending on where it falls between two messages the steepest step
# between neighbours reads 5.0 to 6.67 rad/s^2, plus timestamp jitter; with no limit it reads 10.
# Measured on 3 Dec 2026, 4 + 4 runs: Classic 6.45 or 6.67, new Gazebo 5.4 to 6.65.
BANDS = {("turn", "steepest_spin_step"): (4.9, 7.4)}


def flat(values, prefix=""):
    for key, value in values.items():
        if isinstance(value, dict):
            yield from flat(value, f"{prefix}{key}.")
        else:
            yield f"{prefix}{key}", value


def within(a, b, tolerance):
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(within(x, y, tolerance) for x, y in zip(a, b))
    if isinstance(a, (int, float)) and isinstance(b, (int, float)) and not isinstance(a, bool):
        return abs(a - b) <= tolerance
    return a == b


def in_band(value, band):
    low, high = band
    return isinstance(value, (int, float)) and not isinstance(value, bool) and low <= value <= high


def margin(a, b, tolerance):
    """How much of the tolerance a numeric difference used, for the log."""
    pairs = list(zip(a, b)) if isinstance(a, list) and isinstance(b, list) else [(a, b)]
    try:
        difference = max(abs(x - y) for x, y in pairs)
    except TypeError:
        return ""
    return f" (difference {difference:.4g}, {100 * difference / tolerance:.0f}% of tolerance {tolerance:g})"


def main(results: Path) -> int:
    problems = 0
    reports = {world: (results / f"report_{world}.txt").read_text() for world in set(SCENARIOS.values())}
    for scenario, world in SCENARIOS.items():
        old = dict(flat(json.loads((results / f"classic_{scenario}.json").read_text())))
        new = dict(flat(json.loads((results / f"new_{scenario}.json").read_text())))
        print(f"\n== {scenario}")
        for key in sorted(old.keys() | new.keys()):
            a, b = old.get(key, "(missing)"), new.get(key, "(missing)")
            band = BANDS.get((scenario, key))
            if key in INFO:
                verdict = "INFO (not compared: depends on command timing)"
            elif band:
                ok = in_band(a, band) and in_band(b, band)
                verdict = f"SAME (both within {band[0]:g}..{band[1]:g})" if ok else "UNEXPLAINED"
            elif within(a, b, TOLERANCE.get(key, 0)):
                verdict = "SAME" + (margin(a, b, TOLERANCE[key]) if key in TOLERANCE else "")
            elif key in EXPECTED:
                why, code = EXPECTED[key]
                if code in reports[world]:
                    verdict = f"EXPECTED ({why}; the report says so: {code})"
                else:
                    verdict = f"UNEXPLAINED (expected, but the report lacks {code})"
            else:
                verdict = "UNEXPLAINED"
            problems += verdict.startswith("UNEXPLAINED")
            if key == "topics" and verdict == "SAME":
                a = b = f"{len(b)} topics, same names and types"
            print(f"  {key:24} classic {json.dumps(a)[:64]:66} new {json.dumps(b)[:64]:66} {verdict}")
    print(f"\nunexplained: {problems}")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1])))
