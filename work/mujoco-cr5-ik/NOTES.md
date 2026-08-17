# CR5 prototype notes

## Verified result

- Geometry: original `base_link` and `Link1` through `Link6` COLLADA scenes,
  plus the original TG9801 STL meshes.
- Kinematics: six revolute joints reconstructed from the Unity ArticulationBody hierarchy.
- Gripper: two URDF prismatic joints with 49 mm travel limits, passively held open
  at +/-32 mm by joint equalities (no actuator).
- Wrist hardware: CR5 adapter flange, HKVL-75 fixed flange, and HKVL-75 force
  sensor converted from the supplied STEP files and rigidly mounted to `link6`.
  From robot to gripper the order is fixed flange, force sensor, adapter flange,
  then TG9801. The sensor is axially flipped to face the correct mounting side.
- Tracked frame: a demo TCP at 86 mm beyond `gripper_base`, aligned with the
  measured TG9801 visual finger-tip plane. The source URDF declares 173 mm, which
  is retained only as the original reference frame.
- Runtime input: a moving six-DoF target pose only.
- IK mechanism: mocap target plus a six-DoF weld equality at the TCP.
- Explicit actuator count: zero.
- Runtime analytical or Jacobian IK: none.

The verified nine-second render contains 215 frames. Median position error is
0.414 mm, the 95th percentile is 0.546 mm, maximum position error is 0.589 mm,
and maximum orientation error is 0.051 degrees. Every arm joint moves during the
trajectory, with ranges of 17.6, 4.7, 10.5, 13.0, 8.0, and 14.6 degrees.

A Jacobian condition number was used offline only to reject a singular display
pose. It is not part of the runtime solver or control input.

The display pose places the finger-tip TCP at about `(0.531, -0.093, 0.430) m`
with the gripper tool axis pointing downward. Link4 uses the normal light robot
material; the earlier blue color was only a visual joint highlight.
