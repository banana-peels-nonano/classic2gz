# Roadmap

`classic2gz` is an unofficial tool that helps move ROS 2 simulation packages from Gazebo Classic to the new Gazebo. Not affiliated with Open Robotics.

## v0.1.0

One complete workflow: point the tool at a package, learn exactly what must change, and get the model files rewritten.

**In scope**

- `classic2gz scan <path>` — inventory every Gazebo Classic usage in URDF, xacro, SDF, world, launch, Python, CMake, C++ and `package.xml` files, with file and line. Each item is `auto`, `assisted`, `manual` or `unresolved`. Other text files are screened for Classic names. The result is `clean`, `findings` or `incomplete`, with a distinct exit code for each; `--ignore CODE` accepts items visibly; text or JSON output. **Implemented.**
- `classic2gz migrate <file>` — rewrite supported model plugins and sensors, as text edits that leave the rest of the file byte-identical; preview by default, `--write` to apply:
  - `libgazebo_ros_diff_drive.so` — **implemented; verified in simulation and through ros_gz_bridge**
  - `libgazebo_ros_joint_state_publisher.so` — **same**
  - `libgazebo_ros_imu_sensor.so` — **implemented; verified in simulation and through ros_gz_bridge**
  - `libgazebo_ros_ray_sensor.so` (including `ray` → `gpu_lidar`; LaserScan and PointCloud2) — **same**
  - `libgazebo_ros_camera.so` (plain `type="camera"` sensors only) — **same**

  `scan` only ever says `auto` for what `migrate` rewrites.
- Generated `ros_gz_bridge` YAML for the topics those plugins need.
- A migration report listing every dropped, approximated or unconvertible item with a link to the official documentation.
- Works on xacro sources without a ROS installation.
- Reference test on the public TurtleBot3 Classic model. Expected values come from the plugins' sources, not from the public migrated file, which sets a parameter the new plugin does not read (`odom_publisher_frequency`; `tests/sim/frequency_control.sh` measures the difference).
- A simulator smoke test (`tests/sim/smoke.sh`) that runs migrated output in the new Gazebo and, through `ros_gz_bridge` with the generated bridge file, checks it from a ROS node.
- A comparison against Gazebo Classic itself (`tests/sim/differential/`): the test worlds run in Classic 11 on ROS 2 Humble and, migrated, in the new Gazebo on Jazzy; every value a ROS node measures must match or be a difference the report announces. Runs in CI on every push. **Implemented.**

**Stretch (after the above)**

- `libgazebo_ros2_control.so` → `gz_ros2_control`
- World-file system plugin block insertion

**Explicitly out of scope for v0.1.0**

- Automatic edits to launch files, `package.xml` or `CMakeLists.txt` (reported with exact replacements instead)
- Porting custom C++ plugins
- Material scripts, model database URIs
- ROS 1
- Targeting anything older than Gazebo Harmonic

## Known limitations (will ship documented)

- xacro is read as XML and never evaluated. Content inside macros and conditionals is found and reported whether or not it is active; values that need evaluation are reported as `unresolved`.
- A custom plugin whose source is not under the scanned path cannot be classified and is reported as `unresolved` until declared.
- Files that `xacro:include` pulls from outside the scanned path are listed, not inspected.
- Some Classic parameters have no exact equivalent; these are reported, never silently translated.
- `migrate` treats each file on its own (several files of one robot can share one bridge file). It does not rewrite a plugin inside `xacro:if` / `xacro:unless`, or one that contains xacro elements, entity references or wildcard remappings; it says which and why.
- Topic names that are decided at run time (`spawn_entity.py -robot_namespace`, ROS arguments given to `gzserver`) are not visible in a model file and are not followed.
- Gazebo Classic was run for the two test worlds only. For other configurations, what Classic did is taken from its source code; the README lists what was measured, under "How this was checked".

## After v0.1.0

Ordered by expected value; will be re-ordered by what users actually ask for.

1. More plugins: planar move, depth/RGB-D camera, GPS, force-torque, bumper, P3D, Ackermann.
2. Launch-file rewriting for the common `gazebo_ros` patterns.
3. `--dual` mode: emit a xacro that supports Classic and new Gazebo behind an argument, for projects that must support Humble and Jazzy at once.
4. GitHub Action wrapping `scan`.
5. A community-maintained mapping table as data (YAML), so adding a plugin does not require Python.
6. New-Gazebo version-to-version upgrades (e.g. Harmonic → Jetty) if demand appears.

## Longevity note

A migration tool has a natural end of life. ROS 2 Humble, the last LTS paired with Gazebo Classic, is scheduled for EOL in May 2027; demand should peak around then and decline after. Items 3 and 6 are how the project stays useful beyond that.
