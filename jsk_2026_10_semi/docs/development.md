# Development and verification

For the new single right-wrist reach command, offline tests, fake-controller simulation,
and the staged hardware procedure, see [cloth-corner reach](cloth_corner_reach.md).
The older commands described below remain available with their original behavior.

Source-inspection baseline: 2026-11-13. Commands below are source-derived examples, **not procedures reproduced during this documentation pass**. No ROS, camera, CUDA, or robot availability is assumed on the reader's machine.

Read [architecture](architecture.md) first, then [perception](perception.md) and [motion](motion.md) for the contracts being tested.

## Environment responsibilities

The historical [README](../scripts/fuwa/README.md) specifies Ubuntu 24.04, ROS 2 Jazzy, MoveIt 2, RealSense, DINO/SAM2, and a G1 with Inspire hands. The following division of responsibilities is proposed, not a verified deployment topology.

| Environment | Intended development role |
|---|---|
| macOS | Source editing/review, documentation, dependency-independent diagnostics |
| CPU Ubuntu | ROS integration, bag inspection/replay, geometry checks, mock planning, slow inference experiments |
| GPU Ubuntu | DINO/SAM2 inference and latency/throughput evaluation |
| Physical G1 | Camera/TF validation and separately authorized staged controller/manipulation tests |

The inspected local branch metadata named `fuwa/code-cleanup` at `16c79205901ec8a40a74b23528e1efc2ef268923`. Git status could not run because the system Git launcher required missing Xcode developer tools. Therefore working-tree cleanliness was not established. The checkout was sparse and configured for partial cloning; missing external files must not be interpreted as absent from every repository or branch. Do not assume other machines are synchronized.

## Dependency inventory and setup gaps

| Area | Dependencies visible from imports/configuration |
|---|---|
| ROS processing | rclpy, cv_bridge, sensor_msgs, geometry_msgs, tf2_ros |
| Vision | NumPy, OpenCV, Pillow, PyTorch, Transformers, SAM2 |
| Calibration files | PyYAML |
| Bag tools | rosbag2_py, MCAP storage support, ROS message serialization |
| Planning | moveit_msgs, shape_msgs, external MoveIt server and G1 robot configuration |
| Execution | control_msgs, trajectory_msgs, external hand/arm controllers |
| YOLO experiment | External yolo_msgs definitions and detections publisher |

No pinned environment, local G1 URDF/SRDF, controller YAML, package manifest, or orchestration launch file was available in this subtree. Do not infer a complete installation recipe from this list. Before claiming reproducibility, record exact package/repository revisions, Python version, model revisions, accelerator details, and the external workspace build procedure. Model loading may download weights unless already cached.

For a prepared Ubuntu workspace, the historical environment setup is:

```bash
source /opt/ros/jazzy/setup.bash
source ~/semi_ws/install/setup.bash
```

The workspace path is a historical example, not a required location. Commands below assume the shell is in [scripts/fuwa](../scripts/fuwa).

## Offline checks

These commands print descriptions and do not import ROS in their default paths:

```bash
python3 motion/g1_grasp_planner.py --mode mock
python3 motion/g1_hand_control.py --hand right --action open
```

Expected source-derived behavior: the adapter prints a pelvis-frame pregrasp target and reach command; the hand utility prints six target positions and `DRY RUN`. The adapter has no `--dry-run` flag despite its docstring; omission of `--plan` selects dry run.

With vision dependencies and a local input image, a manual perception experiment is:

```bash
python3 test_grounded_sam2.py --image /path/to/input.jpg --output /path/to/new-results
python3 perception/detect_cloth_corners.py --image /path/to/input.jpg --mask /path/to/new-results/mask.png --output /path/to/new-results/corners.jpg
```

Replace placeholder paths and use a new output directory. These scripts write images/JSON and may load/download models. Expected artifacts are detection/mask previews and corner candidates, not an automated accuracy verdict. Inspect the known offline bottom-corner ordering defect described in [perception](perception.md) before trusting labels.

Offline reconstruction requires matched RGB/depth, corner JSON, and independently validated calibration:

```bash
python3 perception/reconstruct_corners.py --rgb /path/to/rgb.png --depth /path/to/depth.png --corners /path/to/corners.json --calibration /path/to/calibration.yaml --output /path/to/new-results/grasp_3d.json
```

Expect per-corner status and registered XYZ where support is sufficient. The script does not verify input capture-time agreement. Do not fabricate a pelvis transform to satisfy the planner's file contract.

The [tracking diagnostic](../scripts/fuwa/tests/test_sam2_tracking.py) accepts `--frames`, `--mask`, and `--output`; it writes overlays. Its seed mask must correspond to the first frame, not merely have matching dimensions. The [depth diagnostic](../scripts/fuwa/tests/check_corner_depth.py) indexes unregistered depth and is not a metric reconstruction test.

## Camera and bag preparation

First inventory actual topic names/types/QoS and CameraInfo frames on the intended Ubuntu system. Record RGB, depth, both CameraInfo streams, `/tf`, and `/tf_static` with their original headers. Confirm depth encoding/scale and distinguish raw depth from aligned depth. Configure network discovery and a shared time base for multi-machine tests.

The [bag inspector](../scripts/fuwa/tools/inspect_tablecloth_bag.py), [RGB extractor](../scripts/fuwa/tools/extract_rgb_frames.py), and [depth matcher](../scripts/fuwa/perception/extract_matching_depth.py) use hard-coded home-directory bag/output paths. The depth matcher selects RGB index 1186 and prints timestamp difference without imposing a maximum. Review inputs and output locations before running; these are experiment scripts, not general-purpose CLI tools. The inspector's `open_bag` returns `type` instead of its constructed `types` mapping, currently unused by callers.

The [calibration collector](../scripts/fuwa/tools/capture_camera_calibration.py) accepts color/depth CameraInfo topics, required `--depth-scale`, optional `--pelvis-frame`, output path, and timeout. It writes existing calibration/TF into YAML; it does not calibrate the camera. Obtain the scale independently from the driver/device. CameraInfo QoS may need investigation if messages never arrive.

For bag replay, all participating nodes need a coherent clock policy. Several CLI scripts use strict `argparse.parse_args()` and can reject `--ros-args`, including ordinary simulated-time/remapping options. There is no verified turnkey replay recipe yet; resolve this before treating a replay rejection as a perception failure. Do not bypass freshness checks to hide clock mismatch.

## Plan-only MoveIt checks

The historical external launch command is:

```bash
ros2 launch g1_moveit_config demo.launch.py hand_type:=inspire_dfq
```

The launch implementation is unavailable here. Inspect its fake-hardware/controller configuration before using it as a simulation environment; the word `demo` is not evidence of hardware isolation. The hand implementation's RH56DFX naming and launch argument spelling also need reconciliation against the installed package.

With a verified mock MoveIt environment already running:

```bash
python3 motion/g1_plan_approach.py --mode mock --plan
python3 motion/g1_execute_pregrasp.py --mode mock
```

Expected behavior: successful MoveGroup results and RViz display; the first script requests chained pregrasp/approach plans, while the second requests pregrasp only. Neither command requests trajectory execution. A missing server or planning error is a failed check, not evidence of a hardware problem. The chained planner imports ROS even without `--plan`, so its print-only mode still requires ROS Python dependencies.

Inspect start state, final constraints, trajectory continuity between stages, collision scene, and requested wrist link. Save action results and the model/configuration revision. RViz animation alone does not verify a real controller or grasp.

## Online perception-to-plan check

This is an integration procedure to validate, not a confirmed launch recipe:

1. Provide verified RGB/depth/CameraInfo and capture-time TF using a recorded stationary scene or an observation-only setup.
2. Start [the video tracker](../scripts/fuwa/perception/grounded_sam2_tracking_ros.py) with `--image-topic` matching the RGB source. Do not also run the image predictor.
3. Start [the corner node](../scripts/fuwa/perception/cloth_corner_node.py); inspect candidate ordering and mask timestamps.
4. Start [the single-target node](../scripts/fuwa/perception/cloth_target_node.py) with matching depth/CameraInfo topics and a verified positive `depth_scale_m_per_unit` ROS parameter. Its default scale intentionally blocks output. Unlike the strict argparse clients, this node directly initializes rclpy and accepts standard ROS parameter arguments.
5. Confirm target frame, units, capture age, and geometric accuracy before starting the coordinator.
6. In the verified mock MoveIt environment, invoke `python3 motion/g1_grasp_coordinator.py --plan-once` and inspect its pregrasp display.

The four-corner node is an alternative observation output, not a prerequisite for this coordinator. Its default camera namespace differs from the tracker and single-target node. Do not increase timestamp tolerance or target age simply to make an incorrect pipeline appear connected.

## Troubleshooting

| Symptom | Checks grounded in the implementation |
|---|---|
| No mask | RGB topic/QoS, model availability, worker error logs; run only one SAM2 publisher |
| No corners | Empty mask, contour under 500 px², segmentation failure |
| No single target | Scale still zero, missing info/depth/TF, mismatched frames, stale depth, unsupported depth format |
| Increasing delay | Unbounded image-pipeline queue or video inference slower than acquisition |
| Depth exists but no match | Compare capture timestamps with inference latency and finite depth history |
| Target rejected as stale/future | Shared clock, bag simulated time, processing delay, zero timestamp |
| No calibration CameraInfo | Topic names and reliable subscriber versus best-effort publisher |
| No plan | Action server, group/link definition, current state, goal reachability, collision scene |

## Verification records

For each experiment, retain a record containing:

```text
Date / operator:
Source commit and local modifications:
Machine, OS, ROS, Python, dependency/model revisions:
External robot/MoveIt/controller configuration revisions:
Mode: offline / mock planning / separately authorized hardware
Inputs: bag/image identifiers, calibration provenance, topic/frame names
Commands and parameters:
Expected result and acceptance thresholds (chosen before the run):
Observed result and metrics:
Evidence locations: logs, overlays, action results, measurements
Pass/fail, limitations, and follow-up:
```

Suggested future regression coverage: corner ordering, malformed targets, wrong frames/units, missing and stale TF/depth, synthetic registration geometry, chained start-state construction, action failure/timeouts, and explicit no-execution behavior in planning modes. Existing diagnostic scripts do not provide this coverage.

Historical reports cover recognition, 2D corners, mock/chained planning, and hand dry run. Calibrated real-target planning and physical execution remain unverified. Documentation editing and link checks must never be reported as ROS or hardware validation.

## Hardware testing boundary

Physical motion requires explicit authorization and the prerequisites described in [motion](motion.md). No hardware execution command is part of this quickstart. In particular, the direct upper-body sample is not a plan-only test. Establish controller mapping, collision scene, contact geometry, balance handling, emergency stop, and cancellation behavior before a separately reviewed physical procedure.
