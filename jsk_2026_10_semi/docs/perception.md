# Perception and 3D target reconstruction

Source-inspection baseline: 2026-11-13. Algorithms below are implemented, but calibrated G1 reconstruction and end-to-end runtime behavior remain unverified. See [architecture](architecture.md) for topics and evidence terminology, and [development](development.md) for procedures.

## Detection and segmentation

The combined implementations use `IDEA-Research/grounding-dino-tiny`, `facebook/sam2.1-hiera-tiny`, and the prompt `a tablecloth. a piece of fabric. a cloth.`. They select CUDA when available, otherwise CPU; they do not select Apple MPS. Model/library versions are not pinned in the inspected subtree.

| Implementation | Initialization and update | Limitations |
|---|---|---|
| [GroundedSAM2Node](../scripts/fuwa/grounded_sam2_ros.py), `detect`, `segment`, `process_frame` | DINO thresholds 0.25; filters boxes above 60% image area; highest-scoring box seeds SAM2 image prediction; DINO reruns every 10 seconds of processing wall time | Independent frame segmentation, not temporal tracking; cached boxes can become stale; unbounded frame queue |
| [ClothTracker](../scripts/fuwa/perception/grounded_sam2_tracking_ros.py), `detect_box`, `predict_window`, `run_tracking` | DINO initializes object 1; box area must be between 0.1% and 60%; SAM2 video propagation runs on finite windows | Batch latency, JPEG temporary-file overhead, finite queues, no semantic drift test |

The tracker defaults to four fresh frames per window and a queue of twelve. On overflow it drops the oldest queued frame. Between windows it repeats the preceding last frame and seeds its mask, then resets the predictor state after processing. It carries a mask anchor, not persistent predictor state across the entire stream.

Mask validity requires an area fraction between 0.1% and 65% and a largest contour of at least 200 px². Once a window fails, subsequent outputs in that window are zero masks, and DINO restarts next window. This detects some failures but does not prove the tracked object remains cloth.

Outputs are mono8 masks (0/255) and BGR8 previews. Both retain the original image header. Preserving capture time allows reconstruction to find the depth/TF corresponding to the observation rather than inference completion.

The older [standalone DINO visualizer](../scripts/fuwa/grounding_dino_ros.py) uses CPU and different detection API keywords (`box_threshold`, `labels`). Combined implementations use `threshold` and, where labels are read, `text_labels`. Compatibility depends on the installed Transformers version and is unverified.

## Corner candidates

[ClothCornerNode.find_corners](../scripts/fuwa/perception/cloth_corner_node.py) thresholds the mask, selects the largest external contour, rejects area below 500 px², and computes its convex hull. It searches approximation fractions from 0.01 to 0.06 for a quadrilateral; otherwise it uses a minimum-area rectangle.

The vertices are sorted into image-relative top-left, bottom-left, bottom-right, top-right order. Each candidate is shifted inward:

```text
candidate = 0.93 * corner + 0.07 * mean(four corners)
```

The `/cloth/corners_2d` polygon contains these shifted candidates, not raw contour corners. Its `Point32.x/y` values are pixels, z remains zero, and its header describes the source image. The order is an implicit application contract; `PolygonStamped` itself does not encode corner names or pixel units.

This heuristic assumes an approximately quadrilateral visible shape. A convex hull removes concavities, and a rectangle fallback can invent vertices. Sorting by image position does not preserve material-corner identity under rotation, folding, or occlusion. The inward shift is a fraction of image geometry, not a fixed physical grasp margin, and membership inside the actual cloth is not checked afterward.

The offline [detect_cloth_corners](../scripts/fuwa/perception/detect_cloth_corners.py) saves both geometric corners and grasp candidates. **Known defect:** its bottom-pair ordering uses the top pair's x-order, potentially swapping bottom labels. The online implementation sorts the bottom pair correctly. Offline labels must be inspected before reuse; this documentation does not fix the code.

## Two alternative reconstruction nodes

| Setting / behavior | [ClothTargetNode](../scripts/fuwa/perception/cloth_target_node.py) | [Corner3D](../scripts/fuwa/perception/cloth_corners_3d_node.py) |
|---|---|---|
| Output | One selected `/cloth/grasp_target` | All four `/cloth/corners_3d` |
| Consumer | Plan-only coordinator | No inspected motion consumer |
| Default camera prefix | `/camera/camera` | `/head_camera/d435` |
| Depth format | uint16, two-dimensional | `16UC1` or `32FC1` |
| Scale parameter | `depth_scale_m_per_unit=0.0`, blocks output until positive and finite | `0.001` for uint16; floats assumed meters |
| Timestamp tolerance | `max_time_diff_s=0.07` | `0.12` |
| Depth buffer | 150 messages | 100 decoded frames |
| Local radius | `radius_px=4.0` | `5.0` |
| Minimum support | 5 points | `min_points=5` |
| Depth range | Positive, at most `max_depth_range_m=3.0` | Greater than 0.1 and less than 10 m |
| Sampling | All depth pixels | `stride=1` by default |
| Frame parameter | `pelvis_frame=pelvis` | `target_frame=pelvis` |
| Corner selection | `corner=top_right` | Requires exactly four valid candidates |
| TF cache | 60 s | 20 s |

Both accept configurable depth/color-info/depth-info topics. The four-corner node also exposes `corners_topic`; the single-target node fixes its input to `/cloth/corners_2d`.

## Synchronization versus registration

Synchronization selects depth close to the original RGB timestamp. Registration maps measurements between the two cameras. Matching image dimensions or timestamps does not make RGB and raw-depth pixel coordinates interchangeable.

Both nodes select the nearest already-buffered depth timestamp and reject excessive separation. They do not wait for a future closer match. Reconstruction uses the latest received CameraInfo, assuming calibration remains constant during processing.

For depth value `d`, meters-per-unit scale `s`, and rectified pixel `(u_d, v_d)`:

```text
z_d = s * d
x_d = (u_d - cx_d) * z_d / fx_d
y_d = (v_d - cy_d) * z_d / fy_d
p_color = R_color_depth * p_depth + t_color_depth
pixel_color = project(p_color, K_color, D_color)
```

Depth intrinsics come from `CameraInfo.k`; raw RGB projection uses color `k` and distortion `d` through OpenCV `projectPoints`. The implementation assumes rectified depth, but does not generally account for CameraInfo `R`, `P`, ROI, or binning. Verify that the selected driver stream's geometry agrees with those assumptions.

For each candidate RGB pixel, reconstruction selects projected samples inside the configured pixel radius, calculates median color-frame depth, retains samples within 0.025 m of that median, and requires enough remaining points. Their coordinate-wise median becomes the 3D candidate. This reduces outliers but does not distinguish cloth from table: neither online node receives the full cloth mask, and no explicit z-buffer resolves overlapping projections.

## TF and frame conventions

`T_target_source` maps a source-frame point into the target frame. Optical coordinates use +x right, +y down, +z forward. The final operation is:

```text
p_pelvis = R_pelvis_color * p_color + t_pelvis_color
```

The single-target node requests both transforms at RGB time. The four-corner node requests depth-to-color at depth time and color-to-target at RGB time. Neither implements full motion compensation between sensor capture times. Their temporal tolerances assume limited scene/camera motion.

The single-target node rejects zero RGB timestamps, mismatched RGB/CameraInfo and depth/CameraInfo frames, unsupported color distortion models, invalid scale, and several malformed inputs. The four-corner node checks dimensions and RGB frame agreement but lacks equivalent zero-stamp, depth-info-frame, and distortion-model checks. Do not assume the two implementations provide identical validation.

The final message keeps RGB capture time and changes frame_id to the target frame. Missing or out-of-cache TF causes output to be skipped. TF availability does not establish calibration accuracy.

## Offline reconstruction and calibration files

[capture_camera_calibration](../scripts/fuwa/tools/capture_camera_calibration.py) collects existing CameraInfo and TF; it does not estimate calibration. Its YAML contains:

- `color`: width, height, distortion_model, K, D.
- `depth`: width, height, rectified flag, K.
- `depth_scale_m_per_unit`: independently supplied by the operator.
- `T_color_depth`: required optical extrinsics.
- `T_pelvis_color`: optional latest-time snapshot.

The capture tool sets `rectified: true`; that is an assumption, not a measured result. A pelvis snapshot is unsuitable for images captured at a different camera pose.

[reconstruct_corners](../scripts/fuwa/perception/reconstruct_corners.py) reads RGB, uint16 depth, corner JSON, and calibration YAML. It checks dimensions and transform structure, performs registration, and writes per-corner records with `INSUFFICIENT_CORRESPONDENCE`, `DEPTH_DISCONTINUITY`, or `CANDIDATE_ONLY`. Valid records include color optical XYZ and, if a pelvis transform exists, `pelvis_xyz_m`.

The file path loses the online timestamp contract: input images are not checked for temporal agreement. `CANDIDATE_ONLY` means sufficient geometric support, not a verified grasp or certified calibration.

## Limitations and validation priorities

1. Measure registration error and metric target error using known stationary geometry before planning from real observations.
2. Verify depth units, camera frames, distortion model, rectification, and camera-to-pelvis calibration separately.
3. Measure inference latency against depth retention. At an illustrative 30 Hz, 100/150 depth frames cover only 3.3/5 s; actual rates are unknown.
4. Evaluate corner error, identity changes, tracking loss, and reinitialization on recorded cloth motion.
5. Test missing TF, stale images, invalid depth, frame mismatch, and wrong units as explicit rejection cases.
6. Define validity/uncertainty signaling. Currently no-corner output does not explicitly invalidate an earlier target downstream.

Record test inputs, expected outcomes, measured errors, and acceptance criteria using the [development evidence format](development.md#verification-records). No numeric accuracy or throughput claim is established by this baseline.
