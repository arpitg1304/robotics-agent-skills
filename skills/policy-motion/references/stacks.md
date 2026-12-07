# Motion primitives on common stacks

The policy asks for the same things everywhere; what answers changes.

| The policy asks for | `rah live` | ROS 2 with MoveIt | cuRobo or another GPU planner | A bare controller |
| --- | --- | --- | --- | --- |
| Move the tool to a pose | `p.move_to(xyz)`: straight line, fixed top-down tool, reports error and IK residual | Plan and execute to a pose goal; Cartesian path for straight lines | Plan to pose with a collision world | Your own IK plus a joint trajectory |
| Know it arrived | `converged`, `error_m` | Result code, then compare TF of the tool with the goal | Result plus measured state | Compare measured and commanded |
| Know it was reachable | `ik_residual_max_m` | Planning failure or Cartesian fraction below 1 | Planning failure | IK residual |
| Close on a part | `p.close_until_contact()` | Gripper action with effort limit; read position and effort | Same gripper interface | Position steps while watching current or contact |
| Move until touching | Small `move_to` steps while reading state | Cartesian move with a force/torque or effort stop | Same, with a guarded move | Step and watch load |
| Avoid obstacles | The policy's waypoints (no planner) | Planning scene with collision objects | World built from depth or meshes | The policy's waypoints |
| Account for a held part | The policy's carry height | Attach the object to the gripper link in the planning scene | Attach the object to the robot | The policy's carry height |

## Notes

- **`rah live`** has no collision-aware planner: the policy owns waypoints, order and carry
  heights. Its simulator uses velocity-limited kinematic servos and approximate collision, so
  grip behaviour there is the simulator's model, not a real gripper's.
- **MoveIt:** add what perception found to the planning scene before planning, attach the
  grasped object after the grasp and detach it after the release, and plan the carry with the
  object attached. Check the fraction returned by Cartesian planning. See the `ros2` skill for
  actions and lifecycle.
- **Planners with a depth-built world:** rebuild or update the world after each placement,
  since placed parts are new obstacles.
- **Real grippers:** prefer effort or current limits to position targets, and read the
  achieved opening as the grasp check.
- **On hardware every new motion is previewed and approved** (`physical-safety-protocol`).
