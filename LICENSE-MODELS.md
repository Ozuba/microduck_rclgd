# Robot model licenses

The Microduck robot model in this package is derived from
[pollen-robotics/microduck_rl](https://github.com/pollen-robotics/microduck_rl)
(`src/mjlab_microduck/robot/microduck/`, commit `b02fdea4902c2b93b7d34a83a6f05da4ececb7d3`),
Copyright Pollen Robotics. `tools/build_robot.py` regenerates every file below from it.

## Meshes: CC BY-NC-SA 4.0

- `Assets/robot/*.glb`
- `urdf/meshes/*.stl`

These are adaptations of the upstream `assets/*.stl` meshes, licensed under the
**Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License**
(https://creativecommons.org/licenses/by-nc-sa/4.0/). They were **modified**:

- decimated by vertex clustering (0.5 mm grid)
- merged per link and per color, and converted to glTF in Godot axes

The adaptations are licensed under CC BY-NC-SA 4.0 as well. **Non-commercial use only.**

## Model data: Apache License 2.0

- `urdf/microduck.urdf`
- `Scenes/robot/microduck.tscn`
- `Scenes/robot/microduck_model.gd`

These carry the kinematics, inertials, joint limits, actuator parameters and sensor sites of
the upstream MJCF (`robot_walk.xml`, `robot_allcollisions.xml`, `joints_properties.xml`) and the
HOME pose of `microduck_constants.py`, licensed under the Apache License 2.0
(https://www.apache.org/licenses/LICENSE-2.0).

Changes from upstream:

- the beak was split into a `jaw` link
  - hinge and range from [adityakamath/microduck_description](https://github.com/adityakamath/microduck_description), Apache 2.0
  - estimated 15 g box inertia, taken from the head
- the simulated principal inertias are floored at 2e-5 kg·m², and the sole friction is calibrated to 0.5

## Everything else: MIT

The simulator code (`Scenes/`, `addons/microduck_sensors/`, `tools/`, `scripts/`) is under the
MIT license in `LICENSE`. `addons/rclgd/` is part of rclgd.
