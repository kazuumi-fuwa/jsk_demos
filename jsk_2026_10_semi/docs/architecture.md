# G1 tablecloth manipulation architecture

2026-11-18 addition: [cloth-corner reach](cloth_corner_reach.md) adds an optional path
from `/cloth/grasp_target` to a reviewed right-wrist trajectory execution. It uses
`/joint_states`, `/move_action`, `/get_planning_scene`, `/display_planned_path`, and
`/execute_trajectory`. It is plan-only by default; simulation/hardware integration
remains unverified. The baseline below describes the older components and is not a
claim that this new path has been deployed.

Source-inspection baseline: 2026-11-13. This describes the available implementation, not a verified deployment. The inspected checkout is sparse; external G1 packages and runtime configuration were unavailable. No ROS or hardware tests were performed for this baseline.

Read next: [perception](perception.md), [motion](motion.md), and [development](development.md).

## Purpose and current boundary

The intended task is to recognize, grasp, lift, and spread a tablecloth with a Unitree G1 and Inspire hands. The current implementation provides perception experiments, geometric target reconstruction, MoveIt planning clients, and separate execution utilities. It does not implement a complete perception-driven manipulation state machine.

The usable source-level integration boundary is a single cloth candidate producing a **plan-only pregrasp**. The coordinator does not execute approach, grasp, lift, or spreading. Four-corner reconstruction is an alternative output path with no inspected motion consumer.

## Evidence vocabulary

- **Implemented:** source code contains the behavior; runtime correctness is not implied.
- **Verified:** a reproducible test record identifies inputs, environment, result, and limitations.
- **Reported verified:** the existing project README reports success, but supporting results were not available for this inspection.
- **Unverified:** behavior or a dependency still needs runtime evidence.
- **Planned:** intended behavior absent from the inspected implementation.

## Components

| Location | Responsibility |
|---|---|
| [perception](../scripts/fuwa/perception) | Online tracking, corner candidates, two reconstruction variants, offline geometry |
| [motion](../scripts/fuwa/motion) | Target adapters, MoveIt planning, optional pregrasp execution, hand actions |
| [tools](../scripts/fuwa/tools) | Bag extraction and collection of existing camera calibration/TF |
| [tests](../scripts/fuwa/tests) | Manual tracking visualization and depth diagnostics, not a regression suite |
| [main script directory](../scripts/fuwa) | README, older image-based perception, single-image test, YOLO and direct-motion demonstrations |

The existing README lists a legacy directory that was absent at inspection. No project-specific package manifest, launch file, pinned dependency manifest, robot description, or MoveIt/controller configuration was available in this subtree.

## Implemented connections

Solid arrows mean source-level interfaces exist, not that integration has been verified. External camera, TF, MoveIt, and controllers must be supplied separately.

```mermaid
flowchart TD
    RGB[External RGB image stream] --> Image[Embedded DINO + SAM2 image predictor]
    RGB --> Video[Embedded DINO + SAM2 video tracker]
    Image --> Mask[/grounded_sam2/mask]
    Video --> Mask
    Mask --> Corner[cloth_corner_node]
    Corner --> Pixels[/cloth/corners_2d]
    Pixels --> Single[cloth_target_node]
    Pixels --> Four[cloth_corners_3d_node]
    Sensors[External depth + two CameraInfo streams + TF] --> Single
    Sensors --> Four
    Single --> Target[/cloth/grasp_target]
    Four --> All[/cloth/corners_3d: no motion consumer]
    Target --> Coordinator[One-shot pregrasp coordinator]
    Coordinator --> MoveIt[External MoveIt /move_action]
    MoveIt --> Preview[Trajectory display in RViz]
    Coordinator -. Not implemented .-> Task[Approach / grasp / lift / spread]
```

Run only one SAM2 implementation at a time: both publish the same output topics. The standalone [GroundingDinoNode](../scripts/fuwa/grounding_dino_ros.py) publishes a debug image only; it is not a bounding-box producer for the combined nodes. DINO and SAM2 exchange boxes inside each combined process.

```mermaid
flowchart LR
    Data[Recorded RGB / depth / masks] --> Corners[Offline corner extraction]
    Corners --> Reconstruction[Offline registered reconstruction]
    Data --> Reconstruction
    Calibration[CameraInfo and TF snapshot YAML] --> Reconstruction
    Reconstruction --> JSON[Candidate JSON with pelvis_xyz_m]
    JSON --> Planning[Chained pregrasp and approach plans]
    JSON --> Execution[Optional pregrasp executor]
    Planning --> RViz[RViz display]
    Execution --> Action[External ExecuteTrajectory action]
    Action -. Unverified controller mapping .-> G1[Physical G1]
    Hand[Separate hand client] -. Unverified hardware mapping .-> G1
```

## ROS interface reference

Names below are defaults, not an observed runtime graph. Abbreviations:

- RGB: `/camera/camera/color/image_raw`.
- Depth-C: `/camera/camera/depth/image_rect_raw`; Info-C: `/camera/camera/{color,depth}/camera_info`.
- Depth-H: `/head_camera/d435/depth/image_rect_raw`; Info-H: `/head_camera/d435/{color,depth}/camera_info`.
- Display: `/display_planned_path`, `moveit_msgs/msg/DisplayTrajectory`.
- MoveGroup: `/move_action`, `moveit_msgs/action/MoveGroup`.

| Runtime node / source | Subscriptions | Publications | Actions / TF |
|---|---|---|---|
| `grounding_dino_node` / [source](../scripts/fuwa/grounding_dino_ros.py) | RGB: `sensor_msgs/msg/Image` | `/grounding_dino/debug_image`: `Image` | None explicitly |
| `grounded_sam2_node` / [source](../scripts/fuwa/grounded_sam2_ros.py) | RGB: `Image` | `/grounded_sam2/mask`, `/grounded_sam2/debug_image`: `Image` | None explicitly |
| `grounded_sam2_tracking_node` / [source](../scripts/fuwa/perception/grounded_sam2_tracking_ros.py) | CLI-selected RGB: `Image` | Same SAM2 topics | None explicitly |
| `cloth_corner_node` / [source](../scripts/fuwa/perception/cloth_corner_node.py) | Mask: `Image` | `/cloth/corners_2d`: `geometry_msgs/msg/PolygonStamped`; `/cloth/corners_debug`: `Image` | Preserves image header |
| `cloth_target_node` / [source](../scripts/fuwa/perception/cloth_target_node.py) | Corners: `PolygonStamped`; Depth-C: `Image`; Info-C: `sensor_msgs/msg/CameraInfo` | `/cloth/grasp_target`: `geometry_msgs/msg/PointStamped` | Depth optical → color optical → pelvis |
| `cloth_corners_3d_node` / [source](../scripts/fuwa/perception/cloth_corners_3d_node.py) | Corners: `PolygonStamped`; Depth-H: `Image`; Info-H: `CameraInfo` | `/cloth/corners_3d`: `PolygonStamped` | Depth optical → color optical → target frame |
| `g1_plan_approach` / [Planner](../scripts/fuwa/motion/g1_plan_approach.py) | None explicitly | Display | MoveGroup client |
| `g1_plan_approach` / [Coordinator](../scripts/fuwa/motion/g1_grasp_coordinator.py) | `/cloth/grasp_target`: `PointStamped` | Display | Inherited MoveGroup client; requires pelvis frame |
| `g1_plan_approach` / [execution utility](../scripts/fuwa/motion/g1_execute_pregrasp.py) | None explicitly | Display | MoveGroup; optional `/execute_trajectory`: `moveit_msgs/action/ExecuteTrajectory`; optional right-hand action |
| `g1_reach_target` / [source](../scripts/fuwa/motion/g1_reach_target.py) | None | Display | MoveGroup; configurable goal frame |
| `g1_hand_one_shot` / [source](../scripts/fuwa/motion/g1_hand_control.py) | None | None explicitly | `/{right,left}_hand_controller/follow_joint_trajectory`: `control_msgs/action/FollowJointTrajectory` |
| `g1_yolo_reach` / [source](../scripts/fuwa/g1_yolo_reach.py) | YOLO mode: `/yolo/cam0/detections_3d`: `yolo_msgs/msg/DetectionArray` | Display | MoveGroup; detection frame or manual frame |
| `upper_body_move_sample` / [source](../scripts/fuwa/sample_move_pull_cross.py) | `/joint_states`: `sensor_msgs/msg/JointState` | None explicitly | `/{controller}/follow_joint_trajectory`: `FollowJointTrajectory` |
| `camera_calibration_capture` / [source](../scripts/fuwa/tools/capture_camera_calibration.py) | Info-C: `CameraInfo` | YAML file | Latest depth/color and optional pelvis TF |
| `sam2_camera_capture` / [source](../scripts/fuwa/test_grounded_sam2.py) | RGB: `Image` | None | Temporary image-capture node |

TF listeners consume `/tf` and `/tf_static` (`tf2_msgs/msg/TFMessage`). No custom application service or action server was found. Standard node parameter services are outside this table. The [file adapter](../scripts/fuwa/motion/g1_grasp_planner.py) is not a ROS node; it optionally invokes the reach script.

Camera-facing perception subscriptions generally use sensor-data QoS. Corner/target communication uses ordinary depth-10 publishers/subscribers. Display uses reliable, transient-local QoS so a late RViz subscriber can receive the retained plan. Calibration capture requests reliable CameraInfo delivery, which can be incompatible with best-effort publishers.

## Status and missing integration

| Capability | Evidence status |
|---|---|
| DINO/SAM2 image recognition and 2D corners | Implemented; reported verified in the original README |
| Temporal tracking | Implemented; accuracy and latency unverified |
| Timestamp matching and registered 3D targets | Implemented; G1 calibration and real-target accuracy unverified |
| Mock MoveIt and chained planning | Implemented; reported verified |
| Topic target to pregrasp plan | Implemented; end-to-end runtime unverified |
| Hand command dry run | Implemented; reported verified |
| Pregrasp execution and physical hand actions | Implemented interfaces; hardware behavior unverified |
| Contact-pose calibration, scene validation, grasp feedback | Missing from inspected implementation |
| Integrated grasp, lift, spreading, recovery | Planned |

Historical success claims are retained in the [project README](../scripts/fuwa/README.md). No accompanying result logs, fixtures, or quantitative benchmarks were available. The root repository's legacy ROS CI configuration does not establish coverage of this ROS 2 project.

## Development sequence

1. Record external package revisions and make mock planning reproducible.
2. Resolve camera namespaces and define a canonical reconstruction/target contract.
3. Validate registration, depth units, capture-time TF, and measured target errors.
4. Measure latency and size depth history for the operating rate.
5. Demonstrate perception-driven planning with a known collision scene.
6. Calibrate contact poses and implement a task state machine with failure recovery.
7. Perform separately authorized staged hardware validation before extending to spreading.

Keep interface definitions here; algorithm details belong in perception/motion, and runnable procedures and evidence records belong in development.
