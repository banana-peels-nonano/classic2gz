"""The test suite must run in the shell its users actually have: one with ROS sourced.

Sourcing ROS puts its Python packages on PYTHONPATH, including pytest plugins
(launch_testing, ament_*). pytest loads every plugin it can find, and those
fail to import inside a virtual environment that lacks their dependencies.
On the first real machine this project met, that stopped the suite before a
single test ran. pyproject.toml now disables plugin autoloading; this test
keeps it that way.
"""

import os
import subprocess
import sys
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parent.parent


def test_suite_ignores_broken_pytest_plugins_on_pythonpath(tmp_path):
    # A stand-in for ROS: an installed distribution that registers a pytest
    # plugin whose import fails.
    package = tmp_path / "broken_ros_plugin"
    package.mkdir()
    (package / "__init__.py").write_text("import a_dependency_the_venv_does_not_have\n")
    metadata = tmp_path / "broken_ros_plugin-1.0.dist-info"
    metadata.mkdir()
    (metadata / "METADATA").write_text("Metadata-Version: 2.1\nName: broken_ros_plugin\nVersion: 1.0\n")
    (metadata / "entry_points.txt").write_text("[pytest11]\nbroken_ros_plugin = broken_ros_plugin\n")

    environment = dict(os.environ)
    environment["PYTHONPATH"] = os.pathsep.join(filter(None, [str(tmp_path), environment.get("PYTHONPATH", "")]))
    environment.pop("PYTEST_DISABLE_PLUGIN_AUTOLOAD", None)  # the fix must come from pyproject.toml

    run = subprocess.run(
        [sys.executable, "-m", "pytest", "--collect-only", "-q", "-p", "no:cacheprovider", "tests/test_scan.py"],
        cwd=REPOSITORY,
        env=environment,
        capture_output=True,
        text=True,
        timeout=120,
        check=False,
    )
    assert run.returncode == 0, run.stdout + run.stderr
    assert "Error while loading plugin" not in run.stdout + run.stderr
