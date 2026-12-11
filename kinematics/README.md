# kinematics

`inverse_kinematics_wall.py`: analytic inverse kinematics of the FANUC LR Mate 200iD on a wall mounting. The
followers in `../ruckig/` and `../ruckig_kalman/` use it to turn a target point into joint angles. Its own usage and
options are at the top of the file.

## The robot values are those of our robot

The link lengths and joint limits in `inverse_kinematics_wall.py` are the values of **our** robot, a FANUC
**LR Mate 200iD** (standard arm). They match FANUC's robot model `fanuc_lrmate_description` (`lrmate200id`,
fanuc_description v2.3.0). **For any other robot, including other variants of the LR Mate 200iD (e.g. /7L with its
longer arm), change these values to those of your robot.** With wrong values the IK computes joint angles that put
the camera somewhere else than intended, and it cannot tell.

| Value in `inverse_kinematics_wall.py` | Our robot | Meaning |
|---|---|---|
| `D1` | 0.330 m | base to the J2 axis, along J1 |
| `A1` | 0.050 m | offset J1 axis to J2 axis |
| `A2` | 0.330 m | upper arm, J2 to J3 |
| `A3` | 0.035 m | offset of the forearm |
| `D4` | 0.335 m | forearm, J3 to the wrist centre |
| `D6` | 0.080 m | wrist centre to the flange |
| `LIMITS` | J1 -180..180, J2 -100..145, J3 -70..205, J4 -190..190, J5 -125..125, J6 -360..360 deg | joint limits in ROS angles (J3 as in ROS, not as on the pendant) |

Take the values of your robot from its URDF (joint origins and limits, e.g. in
`fanuc_lrmate_description/urdf/<model>_urdf_macro.xacro`) or from the manufacturer's data sheet. Keep the IK, the
URDF and the controller consistent: the collision check uses the URDF, the IK uses the values above.

Two more files hold values of our robot that the followers use:

- `../env_packages/fanuc_lrmate200id_camera_wall_moveit_config/config/joint_limits.yaml`: speed, acceleration and
  jerk limits, read from our controller. Read them from yours.
- `../config.yaml` (`robot.mount_xyz`, `robot.mount_rpy_deg`, `table.height`): where the robot is mounted, see
  [Getting started, step 6](../docs/GETTING_STARTED.md#6-set-up-your-cell).

## Only for robots built like this one

Changing the numbers is enough only for a robot with the same structure: six axes, J2 and J3 parallel, a spherical
wrist (the J4, J5 and J6 axes meet in one point) and FANUC's J2/J3 coupling (pendant J3 = ROS J3 - ROS J2). Any other
structure needs a new inverse kinematics.

## Check after a change

1. Run the tests (they check the IK against its own forward kinematics, not against your robot):

   ```bash
   cd ~/NeuroStun
   uv run --project ~/NeuroStun python -m unittest discover -s tests -v
   ```

2. Compare with the robot model: start the simulation ([Getting started, step
   5](../docs/GETTING_STARTED.md#5-first-run-simulation-with-a-test-target)) and check in RViz that the camera
   reaches the test target exactly. A wrong link length shows up as an offset between the camera and the target.
