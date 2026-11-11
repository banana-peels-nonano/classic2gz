# classic2gz

Scan and migrate ROS 2 simulation packages from **Gazebo Classic** to the **new Gazebo** (Harmonic and later).

> **Status: pre-release.** Only `classic2gz scan` exists today. `classic2gz migrate` is in development; see [ROADMAP.md](ROADMAP.md).
> Unofficial project, not affiliated with Open Robotics.

## Try it

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -e ".[dev]"
classic2gz scan path/to/your_ros2_package
```

`scan` reads files only. It never modifies anything and needs neither ROS nor Gazebo installed.

## What the result means

Every item carries one label:

| Label | Meaning |
|---|---|
| `auto` | Gazebo Classic usage that `classic2gz migrate` is designed to rewrite (not released yet) |
| `assisted` | Gazebo Classic usage with a known replacement, printed in the report; you apply or review it |
| `manual` | Gazebo Classic usage with no known mapping; needs porting by hand |
| `unresolved` | classic2gz could not decide. Either a file could not be inspected, or there is no evidence either way |

The scan ends in one of three states, and the exit code says which:

| Exit | State | Meaning |
|---:|---|---|
| 0 | clean | nothing found, and everything in scope was inspected and decided |
| 1 | findings | Gazebo Classic usage found (there may be unresolved items as well) |
| 3 | incomplete | nothing found, but something is unresolved, or no file could be inspected at all |
| 2 | usage error | bad arguments or a path that does not exist; nothing was scanned |
| 4 | internal error | classic2gz itself failed; no result was produced |

"Clean" is never reported for a path in which nothing was inspected.

## What is inspected

| Files | Treatment |
|---|---|
| `.urdf` `.xacro` `.sdf` `.world` `.gazebo`, and `.xml` files whose root element is a robot or world description | parsed as XML |
| `package.xml` | parsed as XML |
| `.py`, `.launch.xml`, `.launch.yaml`, `.launch`, `CMakeLists.txt`, `.cmake`, C and C++ sources | matched line by line |
| any other text file (shell scripts, Dockerfiles, YAML, CI files, templates...) | screened: searched for Gazebo Classic names, and reported as `unresolved` on a hit |
| meshes, images, archives, recordings, documentation, binary files | not inspected; counted in the report |

Directories are skipped only when a tool has marked them: version-control and cache directories, Python virtual environments, and any directory containing `COLCON_IGNORE`, `AMENT_IGNORE` or `CATKIN_IGNORE` (colcon marks its `build`, `install` and `log` directories this way). Every skipped directory is listed in the report. Symbolic links to directories are not followed and are reported as `unresolved`.

### Custom plugins

A `<plugin filename="libmy_plugin.so">` element does not say which Gazebo it was built for, and its spelling proves nothing. classic2gz decides from evidence, in this order:

1. you declared it: `--modern-plugin libmy_plugin.so`;
2. its source is under the scanned path and uses one simulator's plugin API (`GZ_REGISTER_*_PLUGIN` and `<gazebo/...>` for Classic, `GZ_ADD_PLUGIN` and `<gz/sim/...>` for the new Gazebo);
3. it is one of the plugins that ship with Gazebo Classic.

Otherwise it is `unresolved`. Every plugin accepted as new-Gazebo is listed in the report with the reason.

### xacro

xacro files are read as XML and **never evaluated**. In practice:

- plugins inside `xacro:macro` bodies and `xacro:if` / `xacro:unless` blocks **are** found. They are reported whether or not the branch is active, and the report notes the enclosing construct;
- a value that needs evaluation, such as `filename="${lib}"` or `type="$(arg sensor)"`, is reported as `unresolved`;
- files pulled in with `xacro:include` are scanned if they are under the scanned path. Includes that point elsewhere are listed in the report and not followed.

## Accepting items

```bash
classic2gz scan . --ignore material --ignore plugin.unverified
```

`--ignore CODE` stops items with that code, or any code below it, from counting toward the result. They are **not** removed: the report lists them under "Ignored" with the rule that matched, and the JSON output carries them in `ignored`.

`--format json` produces the same information for tools; `status`, `complete` and `scope` mirror the sections above.

## Known limits

- Line-based matching can miss a package name built from variables, and can match text inside a Python docstring.
- Only files under the scanned path are considered; the result says nothing about packages they depend on.
- Tested on Linux only.

## License

Apache-2.0
