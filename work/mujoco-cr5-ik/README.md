# Dobot CR5 MuJoCo IK and Multi-Object Grasping

This project reconstructs a six-axis Dobot CR5 scene in MuJoCo, adds the TG9801
parallel gripper and a custom wrist stack, and demonstrates constraint-based IK
with scripted pick-and-place tasks.

The three supplied FBX objects have already been parsed, normalized to real-world
dimensions, split by material, and exported as MuJoCo-compatible OBJ meshes:

| CLI key | Source asset | Converted size | Visual parts |
| --- | --- | --- | ---: |
| `tennis` | `Tennis Ball.fbx` | 66.7 mm diameter | 2 |
| `coke` | `Coke Can Assembly.fbx` | 64.8 x 64.8 x 115 mm | 4 |
| `rubik` | `Rubik.fbx` | 57 mm cube | 9 |

Converted meshes and material metadata are stored in
`meshes/grasp_objects/`, so the original FBX files are not required to run the
demo.

## Demo Results

All three scenes complete the full sequence, lift the object by approximately
`0.20 m`, transfer it by `0.18 m`, and release it back onto the table.

### Tennis Ball

![CR5 tennis ball pick and place](docs/media/tennis/cr5_grasp_tennis.gif)

### Coke Can

![CR5 coke can pick and place](docs/media/coke/cr5_grasp_coke.gif)

### Rubik Cube

![CR5 Rubik cube pick and place](docs/media/rubik/cr5_grasp_rubik.gif)

## Quick Start

From the repository root on Windows:

```bat
setup.cmd
run-gui.cmd
```

The GUI provides URDF and STEP import, robot inspection, an embedded CR5 grasp
preview, camera setup, modality selection, visual domain randomization, and
background dataset collection.
Generic imported robots can be inspected and tested separately; the embedded
grasp workflow currently uses the CR5 and TG9801 scene.

![Dataset generator GUI](docs/media/gui-overview.png)

The command-line demos remain available:

```bat
cd work\mujoco-cr5-ik
run-grasp.cmd tennis
run-grasp.cmd coke
run-grasp.cmd rubik
```

Each command writes a GIF, a representative PNG, and a JSON metrics summary to
`grasp-output/<object>/`.

Open the native MuJoCo viewer with:

```bat
run-grasp-interactive.cmd tennis
```

Replace `tennis` with `coke` or `rubik` to select another object. The camera can
be rotated, panned, and zoomed with the standard MuJoCo viewer controls.

## How It Works

The arm target is a full-pose mocap body connected to the real gripper TCP by a
six-DoF weld equality. MuJoCo resolves the six arm joints through the physical
joint constraints; the demo does not command analytical or Jacobian IK joint
angles at runtime.

The TG9801 fingers are position-controlled through one actuator and a mirrored
joint equality. In `physics` mode, bilateral contact advances each finger target
by another `2.5 mm`; the object is still held only by contact, actuator pressure,
and friction. The grasp scene uses an elliptic friction cone with ten no-slip
iterations to reduce numerical sliding. In `hybrid` mode, bilateral contact and
a valid IK pose must first be detected before a weld latch is enabled for
deterministic dataset generation; hybrid results are therefore not contact-only
grasp claims.

The sequence is:

`approach -> descend -> close -> lift -> transfer -> place -> settle -> release -> retreat`

## Model Composition

The CR5 visual meshes originate from the Unity CR5 assets. The TG9801 geometry,
mounting transform, finger joints, and inertias originate from
`sources/gazebo_cr5_with_gripper.urdf`.

The wrist stack order from the robot outward is:

1. HKVL-75 fixed flange, 6.0 mm.
2. HKVL-75 six-axis force sensor, 31.5 mm.
3. CR5 adapter flange, 15.5 mm.
4. TG9801 gripper.

The TCP is placed 86 mm from `gripper_base`, at the measured finger-tip plane.

## Reconvert FBX Assets

Reconversion is optional because the generated OBJ files are committed. To
convert a directory containing all three original FBX files:

```bat
..\..\.venv\Scripts\python.exe convert_grasp_objects.py "D:\path\to\fbx-directory"
```

The converter uses Assimp, triangulates the meshes, preserves material colors,
normalizes scale, and writes one OBJ per material group plus `metadata.json`.

## Tests

```bat
..\..\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

Tests cover converted asset loading, generated MJCF structure, gripper control,
and completion of the full pick-transfer-place-release sequence for all objects.

## User STEP Objects

Install the separate CadQuery/OpenCascade runtime once from the repository root:

```bat
setup-step.cmd
```

Import a STEP file, assigning a stable key and mass in kilograms:

```bat
import-step.cmd "D:\models\part.step" part-name 0.25
```

The command automatically reports:

- Exact STEP bounding-box dimensions.
- Horizontal grasp width.
- Required TG9801 finger travel.
- Required vertical-gripper yaw.
- A reproducible random pick and place position.

Render or inspect a randomized grasp using a fixed seed:

```bat
run-step-grasp.cmd part-name 42
run-step-grasp-interactive.cmd part-name 42
```

The optional third argument selects the grasp mode:

```bat
run-step-grasp.cmd part-name 42 physics
run-step-grasp.cmd part-name 42 hybrid
```

- `physics` uses only finger collision, actuator force, contact, and friction.
- `hybrid` requires bilateral finger contact and then enables a weld latch for
  deterministic dataset generation.

Imported models are stored in `user_objects/`. The importer assumes Z-up STEP
geometry, generates a conservative box collision shape, and rejects objects
whose narrower horizontal dimension exceeds the calibrated `98 mm` inner
opening. Hybrid mode's latch is gated by bilateral contact and IK error; physics
mode never activates the object weld.

## Synchronized Dataset Collection

Collect one randomized, contact-only episode with synchronized RGB, metric
depth, instance segmentation, robot state, and wrist force/torque:

```bat
run-collect.cmd tennis 1 physics
```

For an imported STEP object, use its catalog key:

```bat
run-step-collect.cmd part-name 10 42 physics
```

The fourth optional argument selects an output directory. For full control use
the Python entry point:

```bat
..\..\.venv\Scripts\python.exe collect_dataset.py ^
  --object tennis --episodes 10 --randomize --seed 42 --grasp-mode physics ^
  --camera front --camera left --fps 10 --width 640 --height 480 ^
  --modalities rgb,depth,seg,state --output dataset-output\tennis
```

Built-in camera presets are `front`, `left`, `right`, and `top`. Repeat
`--camera` to collect multiple views. Custom cameras can be added with
`--camera-config camera-config.example.json`; each camera specifies look-at,
distance, azimuth, elevation, and vertical field of view.

Each episode uses the following layout:

```text
capture_000000/
|-- metadata.json
|-- cameras/front/
|   |-- camera.json
|   |-- rgb/000000.png
|   |-- depth/000000.npy       float32 metres
|   |-- depth/000000.png       uint16 millimetre preview
|   `-- seg/000000.png         uint16 instance IDs
`-- state/
    |-- frames.jsonl           full synchronized annotations
    `-- trajectory.csv         compact robot trajectory
```

Every image and state record with the same six-digit index comes from the exact
same MuJoCo timestep. `camera.json` contains the intrinsic matrix and both
world-to-camera and camera-to-world transforms. Per-frame JSON includes joint
positions, velocities and constraint forces, TCP and object poses, IK error,
actuator command/force, bilateral finger contact, grasp force, wrist six-axis
wrench, visible instance labels, and the target object's 2D bounding box.
The collector refuses to write into a non-empty episode directory, preventing
stale frames from an earlier run from being mixed into a new dataset.

## Visual Domain Randomization

Pass `--domain-randomization` to `collect_dataset.py`, `run_grasp.py`, or
`interactive_grasp.py` to randomize lighting, the sky background, floor
checker colors, table color, and object material appearance. The seed is shared
with position randomization, and the sampled visual parameters are stored in
capture metadata. Physics parameters are unchanged.

Generate a fixed-pose comparison sheet with:

```bat
..\..\.venv\Scripts\python.exe render_domain_randomization.py
```

## Automatic Robot URDF Import And IK

For a self-contained URDF whose meshes resolve relative to the URDF file:

```bat
import-robot.cmd "D:\robots\my_robot.urdf" my-robot
run-robot-interactive.cmd my-robot
```

The importer parses the complete link/joint tree, infers the base, selects a
likely TCP from names such as `tool0`, `tcp_link`, `ee_link`, or
`grasptarget`, separates the base-to-TCP arm chain from gripper branches,
stages mesh assets, compiles the URDF with MuJoCo, injects an IK target and
constraint, selects a home pose, and performs a 25 mm dynamic tracking test.

Use the Python command when ROS package paths or automatic choices need an
override:

```bat
..\..\.venv\Scripts\python.exe import_robot.py "D:\robots\robot.urdf" ^
  --key robot-name --package-root "D:\ros_ws\src" --mesh-root "D:\robot_assets" ^
  --base-link base_link --tip-link tool0 --ik-constraint auto ^
  --home 0 -0.78 0 -2.35 0 1.57 0.78
```

Automatic IK policy:

- Chains with six or more movable joints use a full-position-and-orientation
  weld constraint.
- Chains below six movable joints use a position-only connect constraint.
- Redundant chains receive weak joint springs around `home_qpos`.
- `validation.json` records Jacobian rank, requested/achieved motion, final
  error, maximum joint speed, and stability.
- Missing dynamic-link inertia is filled with an explicitly reported 1 g
  placeholder. Such models are suitable for kinematic testing but not trusted
  force/torque data until real inertial values are supplied.

Each successful import creates:

```text
robots/my-robot/
|-- source.urdf
|-- model.imported.xml
|-- model.xml
|-- robot_config.json
|-- validation.json
`-- assets/
```

Supported inputs are expanded `.urdf` files, not raw `.xacro`. Mesh references
may be relative, `file://`, or `package://`; OBJ, STL, and DAE are handled, with
DAE converted to OBJ when necessary. Ambiguous mesh names, multiple URDF roots,
unreachable TCP links, unresolved resources, unstable physics, or failed IK
tracking stop the import with a diagnostic instead of silently producing a bad
robot configuration.

## Contact-Only Physics Baseline

The finger opening was calibrated from the actual STL inner faces: `98 mm` at
zero joint travel. Each finger has a collision pad. After bilateral contact,
physics mode commands another `2.5 mm` of inward travel per finger and never
activates the object weld.

Evaluation uses bilateral contact, at least `0.12 m` lift, at least `0.12 m`
horizontal transfer, and final placement within tolerance:

| Object | Random-position trials | Success |
| --- | ---: | ---: |
| Tennis ball | 20 | 20/20 |
| Coke can | 20 | 20/20 |
| Rubik cube | 20 | 20/20 |
| 80 x 60 x 100 mm STEP box | 20 | 20/20 |

These results evaluate translation within the configured safe workspace;
orientation, mass, and surface parameters are fixed. Raw trial data is stored in
`docs/physics-*-results.json`.

![Contact-only tennis-ball grasp](docs/media/physics-tennis-stable/cr5_grasp_tennis.gif)
