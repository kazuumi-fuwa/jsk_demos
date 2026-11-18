# One right-arm reach toward one cloth corner

Added 2026-11-18. This is an implementation and test procedure, **not a record of a successful ROS, simulated G1, or hardware run**. The external G1 model, MoveIt launch, controllers, and calibration are not present in this checkout.

## What this command does

[g1_reach_cloth_corner.py](../scripts/fuwa/motion/g1_reach_cloth_corner.py) consumes the existing single selected `/cloth/grasp_target` (`PointStamped`, meters, `pelvis`). It plans one right-wrist pose, displays it in RViz, and optionally executes the reviewed trajectory through MoveIt's `/execute_trajectory` action. The default is planning only. The existing planner/coordinator/executor scripts are unchanged.

```text
DINO/SAM2 → cloth_corner_node → cloth_target_node → g1_reach_cloth_corner
                                               → MoveGroup (plan only)
                                               → RViz review
                                               → revalidation
                                               → optional ExecuteTrajectory
```

Select the corner with `cloth_target_node`'s `corner` parameter, e.g. `top_right`. Those names refer to the image, not the robot's right/left. The points are the existing inward-offset candidates, not exact material corners. Do not change the selected corner during a reach.

The goal link remains `right_wrist_yaw_link`. The first test should stop above the corner; there is no finger command, contact approach, grasp, lift, left-arm or dual-arm coordination. The target and robot base must remain stationary. This is one planned reach, not visual servoing.

## Wrist geometry: choose this before hardware use

`--wrist-offset DX DY DZ` is a **corner-to-wrist displacement in pelvis coordinates**, in meters:

```text
wrist_position = selected_cloth_point + wrist_offset
```

`--quaternion QX QY QZ QW` is the wrist orientation in the pelvis frame. It is normalized and must be finite/nonzero. Neither value is estimated by DINO/SAM2.

For a measured wrist-to-contact vector `r` expressed in the wrist frame, a desired wrist rotation `R`, and a chosen stand-off vector `s` in the pelvis frame, calculate:

```text
wrist_offset = s - R * r
```

The chosen hand posture must match the posture used to measure `r`. Inspect the complete hand clearance, not just the wrist. The default offset `(0, 0, 0.12)` and identity orientation are demonstration values for **planning only**; they are not calibrated for Inspire fingers. Positive pelvis Z is not automatically the table normal or gravity direction.

## 1. Offline regression tests

From the repository root, with ordinary Python 3 (no ROS required):

```bash
python3 -B -m unittest discover \
  -s jsk_2026_10_semi/scripts/fuwa/tests \
  -p test_cloth_reach_checks.py -v
```

The tests cover malformed/stale observations, stability, frame checks, workspace bounds, unexpected joints, malformed trajectories, changed robot state, the execution gate, rejection, timeout, late acceptance and interruption. ROS interfaces are replaced with inert stubs in the client tests. These tests cannot validate IK, collisions, controller routing, calibration, or physical stopping.

## 2. Simulation: first inspect a plan in RViz

Use the Ubuntu ROS 2 Jazzy machine with the external G1 workspace built. Commands below assume Bash and a working directory of `jsk_2026_10_semi/scripts/fuwa`.

```bash
source /opt/ros/jazzy/setup.bash
source ~/semi_ws/install/setup.bash
ros2 launch g1_moveit_config demo.launch.py --show-args
```

The workspace path and launch name come from the historical project README; inspect your installed launch and controller configuration. **Confirm that it starts fake/simulated hardware and has no connection to G1 hardware before running it.** There is no verified `use_fake_hardware` flag in this checkout to prescribe. Use a separate ROS domain and no physical bridge for simulation; apply the same domain to every simulation terminal.

Once that external launch has been confirmed to use fake hardware, the historical command is:

```bash
ros2 launch g1_moveit_config demo.launch.py hand_type:=inspire_dfq
```

In another terminal with the same environment/domain:

```bash
python3 motion/g1_reach_cloth_corner.py --source mock
```

This skips cameras and supplies the illustrative cloth point `(0.45, -0.20, -0.10)` m. It requests a wrist position `(0.45, -0.20, 0.02)` m with identity orientation. Reachability depends on your robot model; a failure is useful evidence, not permission to change real-robot limits.

Expected: a successful plan, a printed joint list/duration, and an RViz MotionPlanning trajectory on `/display_planned_path`. **The robot's current joint state does not move in a plan-only test.** Inspect the whole path and wrist/hand clearance. Add table and floor collision boxes with measured dimensions/poses using the RViz MotionPlanning scene editor and publish the scene. This script does not invent obstacle geometry.

The default group is the existing `right_arm_with_waist`. It may plan waist motion. For an arm-only test, inspect your SRDF and use its actual right-arm-only group via `--group`; this repository does not establish that group's name. Do not remove collision objects or permit waist motion just to make an arm-only test pass.

## 3. Simulation: execute through fake controllers

This additionally requires `/execute_trajectory`, `/get_planning_scene`, current stamped `/joint_states`, and a configured fake trajectory controller. Verify with:

```bash
ros2 action list -t
ros2 service list -t
ros2 topic echo /joint_states --once
ros2 control list_controllers
```

The last command applies if the launch uses ros2_control; other controller managers require their own inspection. A MoveIt demo that only visualizes plans may need fake execution configured externally.

For the isolated simulation only, put the verified permitted joint names into a Bash array. Include only the joints appropriate for the selected group; the program rejects any additional trajectory joint, even if stationary.

```bash
# Enter space-separated joint names from the inspected model/plan (no quotation marks).
read -r -p 'Permitted simulated trajectory joints: ' -a REACH_JOINTS
python3 motion/g1_reach_cloth_corner.py --source mock \
  --wrist-offset 0 0 0.12 --quaternion 0 0 0 1 \
  --allowed-joints "${REACH_JOINTS[@]}" --execute simulation
```

Review the displayed path and type `EXECUTE SIMULATION REACH`. Expected: fake joint states change and the action reports completion. This tests the action/controller path and kinematics. It does **not** simulate humanoid balance, cloth dynamics, contact, or grasping. A physics-based G1/cloth simulator is a separate integration not supplied here.

`--execute simulation` is your assertion that the server is isolated; it cannot identify the physical destination of a ROS action. Never use this option on a graph connected to real controllers.

If the simulator provides `/clock`, append `--ros-args -p use_sim_time:=true` to the new reach command and configure the other participating nodes consistently. Fake-hardware demos without `/clock` normally use wall time. The new reach command accepts standard ROS arguments; the older tracking script's strict argument parsing still needs attention for bag replay/simulated time.

## 4. Real camera target, still plan only

First confirm the RGB/depth/CameraInfo topics, depth scale and optical-to-pelvis TF on the real ROS machine. Record a stationary scene and compare its reconstructed target with an independent measurement. Do not invent a TF to make a missing transform error disappear.

Start only one SAM2 publisher. For the default camera namespace, in separate prepared terminals:

```bash
python3 perception/grounded_sam2_tracking_ros.py \
  --image-topic /camera/camera/color/image_raw
```

```bash
python3 perception/cloth_corner_node.py
```

```bash
# DEPTH_SCALE must come from the configured driver/device, in meters per raw unit.
python3 perception/cloth_target_node.py --ros-args \
  -p corner:=top_right \
  -p depth_scale_m_per_unit:="${DEPTH_SCALE:?Set the verified depth scale}"
```

Override the reconstruction node's `depth_topic`, `color_info_topic`, and `depth_info_topic` parameters if your camera uses another namespace. It currently requires uint16 depth, not floating-point depth.

```bash
ros2 topic echo /cloth/grasp_target --once
python3 motion/g1_reach_cloth_corner.py
```

Expected: three distinct increasing observation timestamps, all recent (default two seconds), within 15 mm of one another, with `frame_id: pelvis`. Three stable estimates are a jitter check, not proof of accuracy. Measure inference delay before choosing an age limit; do not relax it to hide a clock mismatch. The plan uses the latest accepted point.

## 5. Hardware reach after the preceding checks

The real MoveIt/controller launch is site-specific and has not been provided. Do not substitute the demo launch as a hardware launch. Verify controller routing, the actual arm-only group and joint names, measured camera/hand geometry, table/floor collision geometry and allowed collision matrix. The robot's support/balance arrangement and physical stop procedure must be established by the G1 operator.

Configure these Bash values from your verified setup, rather than copying simulation defaults:

| Variable | Meaning |
|---|---|
| `ARM_GROUP` | Actual right-arm-only MoveIt group from the installed SRDF |
| `REACH_JOINTS` | Array of that arm's permitted trajectory joints |
| `WRIST_OFFSET` | Three-element array: measured pelvis-frame displacement to a wrist pose that stops above the cloth |
| `WRIST_QUATERNION` | Four-element array: verified wrist orientation, xyzw |
| `REACH_BOUNDS` | Six-element array: measured test region, xmin xmax ymin ymax zmin zmax, covering cloth and wrist |
| `SCENE_OBJECTS` | Array of published table/floor collision object IDs |
| `ARM_CONTROLLERS` | Array of verified MoveIt controller names (not ROS action paths) |

First run the exact intended hardware configuration without the execution option:

```bash
python3 motion/g1_reach_cloth_corner.py --source topic \
  --group "${ARM_GROUP:?Set the verified right-arm group}" \
  --wrist-offset "${WRIST_OFFSET[@]}" \
  --quaternion "${WRIST_QUATERNION[@]}" \
  --workspace "${REACH_BOUNDS[@]}" \
  --allowed-joints "${REACH_JOINTS[@]}" \
  --required-objects "${SCENE_OBJECTS[@]}" \
  --controllers "${ARM_CONTROLLERS[@]}"
```

Missing array values cause argument validation to fail. Inspect RViz and the physical workspace. When ready for the separately supervised real test, rerun that command with `--execute hardware`. It plans again and requires the typed phrase `EXECUTE HARDWARE REACH` after displaying that plan. No hand-opening command is issued.

After confirmation, the command obtains new observations, checks that the target has not moved, checks the collision scene against the pre-plan snapshot, and compares live joint positions against both the planned robot start state and the first trajectory point (default 0.03 rad tolerance; joint observations at most one second old). Any failure aborts without sending the execution goal. The scene check verifies supplied object IDs have geometry and detects scene changes; it cannot establish that the geometry or collision exemptions match reality.

The velocity/acceleration scaling defaults are 0.05 and are limited to at most 0.1. Scaling is relative to configured robot limits; it is not a guaranteed Cartesian speed. Motion timeouts use wall time even with simulated ROS time. `--execution-timeout` must exceed the planned duration by at least five seconds.

Ctrl-C or a timed-out action attempts cancellation, including a bounded wait for late goal acceptance. Cancellation is best effort: if acceptance or stopping cannot be confirmed, the command prints that the outcome is unknown and never retries the motion. Use the physical stop procedure; a disconnected client cannot guarantee the robot stopped. SIGKILL, power loss and process crashes cannot perform cancellation.

After action completion, check the actual wrist/hand pose and measured clearance. MoveIt success alone does not prove grasp/contact. Do not proceed to touching or lifting cloth until that pose and the hand geometry have been validated. During execution this command does not track changing cloth position or replan around newly appearing obstacles; keep the test scene stationary.

## Verification record and remaining limits

Keep commands, model/controller revisions, target observations, calibrated offsets, planned joint list/duration, RViz evidence and measured endpoint error with each run. The local offline tests are separate from the ROS integration and hardware tests above.

Upstream interface references: [MoveIt ExecuteTrajectory](https://github.com/moveit/moveit_msgs/blob/ros2/action/ExecuteTrajectory.action), [planning-scene components](https://github.com/moveit/moveit_msgs/blob/ros2/msg/PlanningSceneComponents.msg), [Jazzy Python action client](https://github.com/ros2/rclpy/blob/jazzy/rclpy/rclpy/action/client.py). These define transport behavior; they do not verify the installed G1 controller configuration.
