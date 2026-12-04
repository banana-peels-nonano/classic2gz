"""The comparison against Gazebo Classic must fail on real regressions and not on Classic's run-to-run noise.
Values below are from runs measured on 3 Dec 2026 (Classic 11.10.2 / gz-sim 8.15)."""
import importlib.util
import json
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location("compare", Path(__file__).parent / "sim" / "differential" / "compare.py")
compare = importlib.util.module_from_spec(spec)
spec.loader.exec_module(compare)

DRIVE = {
    "topics": ["/cmd_vel geometry_msgs/msg/Twist", "/odom nav_msgs/msg/Odometry"],
    "odom_frames": [["odom", "base_footprint"]], "odom_rate": 20.0,
    "cruise_vx": 0.0, "cruise_wz": 0.5, "accel_range": [-0.006, 0.009], "steepest_spin_step": 6.67,
    "final_xy": [0.0004, -0.0002], "final_yaw": 2.2507, "vx_integral": 0.0003, "wz_integral": 2.2505,
    "odom_drift": 0.0001, "heading_drift": 0.0002,
    "pose_covariance_diag": [1e-05, 1e-05, 0.001], "twist_covariance_diag": [1e-05, 1e-05, 0.001],
    "tf_pairs": [["odom", "base_footprint"]], "js_names": ["l", "r"], "js_rate": 10.0, "js_fields": [2, 2, 0],
}
SENSORS = {"imu": {"frame": "base_link", "acc_z": 9.8, "rate": 50.0, "q": [0, 0, 0.2474, 0.9689]}}
NOTES = "plugin.diff_drive.covariance plugin.joint_state_publisher.effort"


def results(tmp_path, classic_turn=None, new_turn=None, report=NOTES):
    new = {**DRIVE, "pose_covariance_diag": [0, 0, 0], "twist_covariance_diag": [0, 0, 0], "js_fields": [2, 2, 2],
           "steepest_spin_step": 5.4, "final_yaw": 2.2505, "vx_integral": 0.0}
    for side, data in (("classic", DRIVE), ("new", new)):
        for scenario in ("straight", "turn"):
            values = {**data}
            if scenario == "straight":
                values.update(cruise_vx=0.3, cruise_wz=0.0, steepest_spin_step=0.03)
            override = {"classic": classic_turn, "new": new_turn}[side] if scenario == "turn" else None
            values.update(override or {})
            (tmp_path / f"{side}_{scenario}.json").write_text(json.dumps(values))
        (tmp_path / f"{side}_sensors.json").write_text(json.dumps(SENSORS))
    for world in ("drive", "sensors"):
        (tmp_path / f"report_{world}.txt").write_text(report)
    return tmp_path


def test_matching_runs_pass(tmp_path, capsys):
    assert compare.main(results(tmp_path)) == 0
    assert "% of tolerance" in capsys.readouterr().out


def test_classic_overshooting_for_a_moment_is_not_a_difference(tmp_path):
    # Classic's two modes: steepest step 6.67 or 6.45, heading 2.2496 or 2.2507; the peak no longer counts.
    assert compare.main(results(tmp_path, classic_turn={"steepest_spin_step": 6.45, "final_yaw": 2.2496})) == 0


def test_classic_receiving_the_stop_command_late_is_not_a_difference(tmp_path):
    # CI run #7 (4 Dec 2026): same 0.300 m/s, stopped one 20 Hz period later, 15 mm further, odometry consistent.
    late = {"final_xy": [0.0154, 0.0002], "vx_integral": 0.0152, "final_yaw": 2.275, "wz_integral": 2.2748}
    assert compare.main(results(tmp_path, classic_turn=late)) == 0


def test_no_turning_limit_fails(tmp_path, capsys):
    assert compare.main(results(tmp_path, new_turn={"steepest_spin_step": 10.0})) == 1
    assert "UNEXPLAINED" in capsys.readouterr().out


@pytest.mark.parametrize("field, value", [("cruise_wz", 0.47), ("heading_drift", 0.02), ("odom_drift", 0.1),
                                          ("odom_frames", [["odom", "x"]])])
def test_a_real_difference_fails(tmp_path, field, value):
    assert compare.main(results(tmp_path, new_turn={field: value})) == 1


def test_an_expected_difference_the_report_does_not_announce_fails(tmp_path, capsys):
    assert compare.main(results(tmp_path, report="plugin.diff_drive.covariance")) == 1
    assert "the report lacks plugin.joint_state_publisher.effort" in capsys.readouterr().out
