# Motion planning and execution boundaries

2026-11-18 addition: [one cloth-corner reach](cloth_corner_reach.md) documents the new
`g1_reach_cloth_corner` command: online or mock target, plan-only default, and optional
reviewed right-wrist execution with revalidation. The descriptions below cover the
older entry points; their behavior has not been changed.

2026-12-18 addition: `g1_spread_sequence.py --pick-from live|PICK_JSON` replaces the
fixed PREPARE with a perceived two-hand pick ([cloth_pick_stages](../scripts/fuwa/motion/cloth_pick_stages.py)):
PICK_PREGRASP -> PICK_DESCEND -> GRASP (both hands close after typed confirmation)
-> PICK_LIFT, then the existing LIFT. `--reach-only` stops after PICK_DESCEND. Grasp
points are the two pelvis-nearest corners of `/cloth/corners_3d`, moved inward by
configured insets. Grasp success is operator-confirmed only. Offline geometry tests
exist; MoveIt and hardware runs have not been performed.
Phased runs: `--stop-after PICK_DESCEND|GRASP|PICK_LIFT`, `--grasp-mode attached`
(operator attaches the cloth), `--handover` (spread phase alone). A failed or
interrupted `--execute` run opens a recovery menu (HOLD / RELEASE / RETRACE /
SAFE POSE, [sequence_recovery](../scripts/fuwa/motion/sequence_recovery.py)); nothing moves without
typed confirmation. [preflight_check](../scripts/fuwa/tools/preflight_check.py) is a read-only
readiness check. Procedure: [LAB_PROCEDURE](../scripts/fuwa/LAB_PROCEDURE.md).
`--approach` walks by `/cmd_vel` (open loop per step) until the perceived near cloth
edge is at `pick.approach.target_x_m`, re-perceiving after each step (closed loop at
the stops); the pick surface collision box is estimated from the corners and
refreshed per step. Pick-only runs may omit `--near-m` (spread table not modelled).

Source-inspection baseline: 2026-11-13. MoveIt clients are implemented; external robot models, controller routing, and physical execution remain unverified. See [architecture](architecture.md) for ROS interfaces and [development](development.md) for planning-only procedures.

## A cloth point is not a wrist pose

Perception returns a surface point in meters. Planning requires a position and orientation for a particular robot link. The main planner constrains `right_wrist_yaw_link`, not a fingertip contact frame.

The implementation adds a +pelvis-Z offset to the cloth point and assigns an identity quaternion by default. It does not estimate a surface normal, choose a grasp orientation, or compensate for wrist-to-fingertip geometry. +pelvis Z is assumed to be a useful lift direction; its relation to gravity must be checked against the external model and robot state.

For a future calibrated contact frame, the necessary relationship is conceptually:

```text
T_pelvis_wrist = T_pelvis_contact * inverse(T_wrist_contact)
```

This is a design requirement, not implemented behavior. Hand configuration may change the contact geometry, so a fixed offset must be justified for the selected grasp posture.

## Planning entry points

| Source | Input and behavior |
|---|---|
| [g1_reach_target](../scripts/fuwa/motion/g1_reach_target.py) | CLI XYZ, frame, quaternion; one plan and RViz display |
| [g1_grasp_planner](../scripts/fuwa/motion/g1_grasp_planner.py) | Mock/file target; prints a reach command by default; `--plan` invokes it; pregrasp offset defaults to 0.10 m |
| [g1_plan_approach](../scripts/fuwa/motion/g1_plan_approach.py) | Mock/file target; dry run unless `--plan`; plans pregrasp and approach in sequence |
| [g1_grasp_coordinator](../scripts/fuwa/motion/g1_grasp_coordinator.py) | Topic target; requires `--plan-once`; one pregrasp plan only |
| [g1_execute_pregrasp](../scripts/fuwa/motion/g1_execute_pregrasp.py) | Plans pregrasp by default; separate opt-in execution path |
| [g1_yolo_reach](../scripts/fuwa/g1_yolo_reach.py) | Independent manual/YOLO bounding-box-center planning experiment; no execution |

File loaders require a selected target with `status=CANDIDATE_ONLY` and three finite `pelvis_xyz_m` values. They reject camera-only coordinates, but do not establish calibration provenance, observation freshness, reachability, or grasp validity. Mock coordinates are `(0.45, -0.20, -0.10)` m and are demonstration inputs, not measurements.

## MoveIt request semantics

[Planner.plan and constraints](../scripts/fuwa/motion/g1_plan_approach.py) request:

| Property | Value |
|---|---|
| Group | `right_arm_with_waist` |
| Goal link | `right_wrist_yaw_link` |
| Goal frame | `pelvis` |
| Position region | Sphere, radius 0.01 m |
| Orientation tolerances | 0.3 rad on each axis |
| Attempts / allowed time | 10 / 10 s |
| Velocity / acceleration scaling | 0.05 / 0.05 |
| Planning mode | `plan_only=True` |

The basic reach and YOLO examples use 0.1 scaling. Group definitions, actual joints, kinematics solver, limits, collision geometry, and controllers reside in unavailable external packages. The client sends a group name; that does not verify its external definition.

Position/orientation constraints specify an acceptable end pose. They do not constrain the entire approach to a straight line. MoveIt success means success under its configured model and scene, not physical safety or successful contact.

## Chained plans

The chained planner defaults to pregrasp at target Z + 0.12 m and approach at target Z + 0.06 m. It requires `0.03 <= approach_clearance < pregrasp_lift <= 0.30`.

`chained_start` copies the first result's start state and replaces trajectory joints with their final planned positions. It clears outdated velocities/efforts and supplies that predicted state to the second request. This is necessary because plan-only operation leaves actual robot joints unchanged.

Both trajectories are published for display. They are not executed, and the code does not establish a single continuously retimed execution trajectory or Cartesian contact approach.

## Topic coordination

[Coordinator](../scripts/fuwa/motion/g1_grasp_coordinator.py) accepts finite targets only in `pelvis`. It waits up to 30 s by default, rejects zero timestamps, age over 5 s, or timestamps more than 0.5 s in the future, then adds a 0.12 m pregrasp offset and plans with identity orientation.

The age check occurs before waiting for the MoveIt server and planning; it is not repeated afterward. The code normally proceeds after its first accepted target rather than maintaining continuous servo control. It does not consume `/cloth/corners_3d`, execute motion, or invalidate an accepted target on later tracking loss.

Coordinator and executor instantiate/inherit `Planner`, so their runtime name is also `g1_plan_approach`. Concurrent use can make graph and parameter inspection ambiguous.

## Execution and hands

[g1_execute_pregrasp](../scripts/fuwa/motion/g1_execute_pregrasp.py) rejects execution in mock mode. File mode plus `--execute` requires typed `EXECUTE PREGRASP` confirmation. Optional hand opening requires execution mode; after opening, a second `CONTINUE ARM` confirmation precedes the arm action. Only pregrasp is executed through `ExecuteTrajectory`.

The plan is generated before confirmation and optional hand motion. The script does not independently revalidate the scene/state after those delays. Execution checks a MoveIt result code but does not observe cloth contact or independently establish the physical outcome.

[g1_hand_control](../scripts/fuwa/motion/g1_hand_control.py) defaults to printing a dry run. Its execution branch requires a typed hand/action phrase. It commands six proximal joints, ordered thumb yaw, thumb pitch, index, middle, ring, pinky, with `R_` or `L_` prefixes. Open is six zeros; closed is `(0.3, 0.6, 1.7, 1.7, 1.7, 1.7)`. Duration defaults to 3 s and must be finite within 1–15 s.

These are fixed joint targets. Hardware joint mapping, limits, finger clearance, and contact behavior are unverified. The helper `send_hand_goal` sends directly and does not contain the CLI confirmation gate. A timeout raises an error without explicitly cancelling an accepted goal; the robot may still be acting.

## Direct sample is a different execution path

[sample_move_pull_cross](../scripts/fuwa/sample_move_pull_cross.py) sends a `FollowJointTrajectory` goal directly to a configurable controller, default `upper_body_controller`. It waits for upper-body joint positions, then constructs fixed poses and a return trajectory. It has no plan-only flag or interactive execution gate and bypasses MoveIt planning.

Its pose dictionaries include hand joints, but the outgoing trajectory list contains upper-body joints only. Logging accesses hand entries in the received joint dictionary even though startup only requires upper-body joints, which can raise `KeyError`. Treat it as an unverified direct-motion experiment, not the tablecloth task controller.

## Unresolved requirements before physical use

- Calibrated contact geometry and justified wrist orientation.
- Verified camera-to-robot frames, observation age, and unit scale.
- Table/floor collision objects and collision-model validation. These clients do not populate or verify them.
- Actual controller mapping and current-state validity; the group includes waist motion, so balance requires separate consideration.
- Defined cancellation, timeouts, emergency-stop procedure, and recovery behavior.
- Grasp verification beyond an action success code, followed by an explicit lift/spread state machine.

Low speed scaling and typed confirmation are useful gates, but do not implement these requirements. Physical testing requires separate explicit authorization.

## Known code issues

The unused `slow_down_trajectory` helper in [g1_reach_target](../scripts/fuwa/motion/g1_reach_target.py) references `deepcopy` without importing it. Basic reach/chained planning quaternion validation does not consistently reject non-finite inputs, unlike the executor. Several action-result waits are unbounded. These are static findings, not reproduced failures in this documentation pass.

Recommended verification progresses from deterministic target validation and chained-state tests, to mock MoveIt plans with a known scene, to controller failure/cancellation tests, and only then separately authorized physical trials. Evidence requirements are in [development](development.md#verification-records).
