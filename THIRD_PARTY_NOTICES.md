# Third-Party Assets

The repository's MIT license applies to original project code and documentation.
It does not automatically grant redistribution rights for third-party robot,
gripper, CAD, or object assets.

## Runtime dependencies

The project installs these packages from their normal package indexes and does
not vendor their source code:

- MuJoCo
- NumPy
- Pillow
- ImageIO
- Trimesh
- PyCollada
- AssimpPy
- CadQuery and OpenCascade for optional STEP conversion

Refer to each dependency's package metadata and upstream repository for its
license terms.

## Model and media provenance

The demonstration assets were converted from model files supplied during local
development:

| Asset | Local provenance | Repository use |
| --- | --- | --- |
| Dobot CR5 | Unity CR5 model assets and a CR5 URDF | Robot visuals and IK/grasp scene |
| TG9801 gripper | `gazebo_cr5_with_gripper.urdf` and associated meshes | Gripper visuals and control geometry |
| HKVL-75 wrist stack | User-supplied STEP assemblies | Wrist visual meshes |
| Tennis ball, coke can, Rubik cube | User-supplied FBX models | Built-in grasp targets |
| Dobot Magician and Franka Panda | Locally available robot descriptions | Rendered IK demonstrations and importer validation |

These assets are included for research and portfolio demonstration. Their
original licenses were not present in the supplied local files, so they are not
covered by this repository's MIT license. Before publicly redistributing the
repository, the maintainer should confirm the original license or replace each
asset with a clearly redistributable equivalent.

Generated screenshots, GIFs, and sample datasets inherit any restrictions that
apply to the model assets visible in them.
