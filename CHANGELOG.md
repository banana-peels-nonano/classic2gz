# Changelog

All notable changes to classic2gz. Versions follow [Semantic Versioning](https://semver.org/); before 1.0, a minor version may change behaviour.

## 0.1.0 — 2026-12-03

First release.

### `classic2gz scan`

- Inventories Gazebo Classic usage in URDF, xacro, SDF, world, launch, Python, CMake, C/C++ and `package.xml` files, with file and line; other text files are screened for Classic names.
- Labels each item `auto`, `assisted`, `manual` or `unresolved`, and ends `clean`, `findings` or `incomplete`, each with its own exit code. "Clean" is never reported when nothing could be inspected.
- Custom plugins are classified from evidence (declared with `--modern-plugin`, found in source under the scanned path, or known Classic plugins), never from their names.
- Text or JSON output; `--ignore CODE` keeps accepted items visible in the report.

### `classic2gz migrate`

- Rewrites five Gazebo Classic ROS plugins for the new Gazebo: diff drive, joint state publisher, IMU, lidar (`ray` sensors, LaserScan and PointCloud2) and camera.
- Edits the file as text: everything outside the rewritten elements stays byte-identical, and this is checked on every run.
- Topic names are resolved as ROS resolved them for the Classic plugin (namespace, remappings), and a matching `ros_gz_bridge` configuration is generated.
- Classic defaults that differ from the new plugin's are written out; for a diff drive with an acceleration limit, the turning limit Classic's per-wheel limit implied is written too.
- Every approximation, dropped parameter and difference in behaviour is listed in the report, with its reason; changes needed in other files (world systems) are listed separately.
- Preview by default; `--write` writes the model and the bridge file together, or neither.
- Several files of one robot can be migrated in one run into one shared bridge file; if any file cannot be migrated, none is written.
- Classic plugins that `migrate` does not rewrite are listed under "Skipped", with what to do instead.

### Verification

- Unit tests on Python 3.10 to 3.13.
- A simulator smoke test running migrated output in Gazebo Harmonic, from Gazebo and from ROS 2 through `ros_gz_bridge`.
- A comparison against real Gazebo Classic 11 on ROS 2 Humble: of 60 values a ROS node measures from the test worlds, 49 match and 11 differ in ways the migration report announces. Runs in CI.
