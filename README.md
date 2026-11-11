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

Each finding is labelled:

| Label | Meaning |
|---|---|
| `auto` | `classic2gz migrate` will rewrite it |
| `assisted` | the exact replacement is known and printed; you apply or review it |
| `manual` | no known mapping; needs porting by hand |

Exit code is `0` when nothing was found, `1` when findings exist, `2` on usage errors.

## License

Apache-2.0
