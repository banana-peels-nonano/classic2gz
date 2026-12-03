# Contributing

Bug reports with a real model file are the most useful contribution. A migration that went wrong, a plugin `scan` mislabelled, a report that said something untrue: open an issue with the file (or the smallest part of it that shows the problem), the command you ran and its full output.

## Setting up

```bash
git clone https://github.com/banana-peels-nonano/classic2gz.git
cd classic2gz
python3 -m venv .venv && . .venv/bin/activate
pip install -e ".[dev]"
python -m pytest -q
```

The unit tests need neither ROS nor Gazebo. Two further checks need simulators:

- `bash tests/sim/smoke.sh` runs migrated test worlds in the new Gazebo and, if ROS 2 and `ros_gz_bridge` are installed, checks them from a ROS node. Needs Gazebo Harmonic; ROS 2 Jazzy for the ROS part.
- `tests/sim/differential/` compares the same worlds in real Gazebo Classic (Ubuntu 22.04, ROS 2 Humble) against their migrated copies in the new Gazebo. CI runs it on every push; the scripts say how to run each side by hand.

## How the code decides things

- **From the plugins' source, not their documentation.** Every mapping in `src/classic2gz/transforms.py` follows what the Classic plugin and its new counterpart actually do. Comments name the file and, where it matters, the line. A difference that matters to a user becomes a note in the report.
- **Nothing lossy is silent.** If a value is approximated, dropped or cannot be read, the report says so under "Review", with the reason.
- **Only the plugin changes.** `migrate` edits text; everything outside the rewritten elements must stay byte-identical, and the tool checks this on every run.
- **`scan` and `migrate` agree.** `scan` labels a plugin `auto` only if `migrate` would rewrite it; both use the same check.

## Adding a plugin

1. In `src/classic2gz/knowledge.py`, add or update the plugin's entry in `PLUGINS`: what `scan` reports and which parameters are lossy.
2. In `src/classic2gz/transforms.py`, write the rewrite function, list the parameters it reads in `VALUE_TAGS`, and register it in `TRANSFORMS`.
3. Add tests in `tests/`: defaults written out where Classic's and the new plugin's differ, every review note, and at least one file a user might actually have.
4. If the plugin can be run headless, add it to a test world in `tests/sim/` so the smoke test and the Classic comparison cover it.

Before opening a pull request, `python -m pytest -q` must pass. Say in the description what you verified and how (tests, a simulator run, a source reference).

## License

Contributions are accepted under the project's license, Apache-2.0 (section 5 of the license).
