# `global_map/new` Pipeline README

This document describes the self-contained staged pipeline inside `global_map/new` , from depth+RGB point cloud generation to BEV obstacle extraction, tracking, dynamic/static classification, and short-horizon prediction.

## 1) Scope and Folder Layout

This README covers:

- `depth_rgb_stage1`
- `depth_rgb_stage2`
- `depth_rgb_stage3`
- `depth_rgb_stage4`
- `depth_rgb_stage5`


## 2) Coordinate Conventions

- Camera frame is OpenCV style:
  - `X`: right
  - `Y`: down
  - `Z`: forward
- Stage-1 height definition:
  - `height_rel = -Y + camera_height_m` (height from ground)
- Stage-2 BEV axes:
  - `x_grid = floor(X / res)`
  - `y_grid = floor(Z / res)`
- Occupancy visuals are presented in BEV orientation with forward direction upward.

## 3) Installation Guide

## 3.1 Python

Recommended: Python 3.10+

## 3.2 Minimal dependencies for Stage1-5

```bash
pip install numpy opencv-python open3d
```

Notes:

- `open3d` is required by Stage-1 for PLY writing and optional preview windows.
- Stage-3/4/5 do not require deep learning frameworks.

## 3.3 Run location

Because each stage uses local imports (e.g., `from cli import ...`), run each stage `main.py` either:

- from inside that stage directory, or
- by absolute path (Python adds the script directory to import path).

## 4) End-to-End Stage Linkage

1. Stage-1 consumes RGB+depth directories and writes per-frame NPZ + raw/filtered PLY.
2. Stage-2 consumes Stage-1 NPZ and builds BEV grids + occupancy + bboxes + obstacle descriptors.
3. Stage-3 consumes Stage-2 BEV NPZ and assigns track IDs with propagated previous-frame matching + KF update.
4. Stage-4 consumes Stage-3 track NPZ and classifies each track as dynamic/static.
5. Stage-5 consumes Stage-4 dynamic classification NPZ and predicts dynamic-track bboxes at horizon.

## 5) Stage-1 (`depth_rgb_stage1`)

Entrypoint: `depth_rgb_stage1/main.py`

Purpose:

- Start from paired RGB and depth frames (same nth lexicographic order).
- Convert valid depth pixels into 3D camera-frame points using intrinsics (and distortion if provided).
- Apply manual tilt correction (pitch + roll) so geometry is aligned before filtering.
- Compute per-point relative height from ground and remove points outside the allowed height band.
- Save both raw and height-filtered point clouds plus per-frame NPZ, which become the direct input to Stage-2.

## 5.1 Inputs

- RGB directory
- Depth directory (assumed millimeters)
- Camera intrinsics (`fx,fy,cx,cy`)
- Tilt/height parameters

## 5.2 Outputs

Inside `<stage1_output>/`:

- `pointcloud_raw/frame_XXXXXX.ply`
- `pointcloud_filtered/frame_XXXXXX.ply`
- `frame_npz/frame_XXXXXX.npz`
- optional `first_frame_picks.txt` if point-picking enabled on point cloud 

`frame_npz` keys:

- Frame ID
- Valid depth-pixel indices
- Tilt-corrected 3D points (camera frame)
- Per-point RGB
- Per-point relative height from ground
- Per-point keep mask from height gating
- Height threshold used for this frame
- Summary stats (total pixels, valid depth count, kept count, min/max relative height)

## 5.3 Parameter Inventory

| Name | Type | Default | Unit | Meaning |
|---|---|---:|---|---|
| `--rgb-dir` | external | required | path | RGB frames dir |
| `--depth-dir` | external | required | path | Depth frames dir |
| `--output-dir` | external | required | path | Stage-1 output root |
| `--fx --fy --cx --cy` | external | required | pixels | Camera intrinsics |
| `--dist-coeffs K1 K2 P1 P2 K3` | external | none | coeffs | Distortion for undistort-before-backprojection |
| `--pitch-down-deg` | external | required | deg | Downward pitch input |
| `--roll-deg` | external | `0.0` | deg | Clockwise roll input |
| `--camera-height-m` | external | required | m | Camera height above ground |
| `--extra-height-above-camera-m` | tunable | `0.15` | m | Upper gate margin above camera height |
| `--max-depth-m` | tunable | `100.0` | m | Max valid depth after mm->m |
| `--eps-depth-m` | tunable | `1e-3` | m | Min valid depth |
| `--rgb-ext` | external | `.png` | ext | RGB file extension |
| `--depth-ext` | external | `.png` | ext | Depth file extension |
| `--no-preview-first-frame` | tunable | false | flag | Disable Open3D first-frame preview |
| `--pick-points-first-frame` | tunable | false | flag | Enable point picking on first raw cloud |

## 5.4 Fixed Internal Constants / Rules

- Depth is loaded as **millimeters** and converted to meters.
- `NaN/Inf -> 0`, then clipped to `[0, max_depth_m]`.
- Valid depth mask: finite AND `(depth > eps_depth_m)` AND `(depth <= max_depth_m)`.
- Pairing is nth-frame by **lexicographic filename sort**.
- Tilt correction matrix:
  - `R = Rz(-roll) @ Rx(-pitch)`
- Height:
  - `height_rel = -Y + camera_height_m`
- Keep mask:
  - `0 <= height_rel <= (camera_height_m + extra_height_above_camera_m)`

## 6) Stage-2 (`depth_rgb_stage2`)

Entrypoint: `depth_rgb_stage2/main.py`

Purpose:

- Consume Stage-1 filtered points/colors/heights and project them into a BEV cell grid using chosen bounds and resolution.
- Aggregate each cell into stable summaries (representative height, height spread, mean color, and point count).
- Mark occupied cells from local vertical structure (height range), then suppress sparse noise (`min_count`) and bridge short gaps (`gap_length`).
- Group connected occupied regions into obstacles and compute one bounding box + descriptor set per obstacle.
- Let the user tune BEV parameters on the first frame, then apply those accepted settings consistently to all remaining frames.

## 6.1 Inputs

- Stage-1 output root (expects `frame_npz/`) or direct `frame_npz` path.

## 6.2 Outputs

Inside `<stage2_output>/`:

- `bev/frame_XXXXXX.npz`
- `occupancy_png/frame_XXXXXX.png` (binary occupancy)
- `occupancy_bbox_png/frame_XXXXXX.png` (occupancy + bbox overlays)
- `pointcloud_bbox_ply/frame_XXXXXX.ply` (filtered cloud + cuboid edges)
- `bev_selected_config.npz` (first-frame chosen sliders)

`bev/*.npz` includes:

- Per-cell maps:
  - representative cell height (P90),
  - cell height range (max-min),
  - mean cell color,
  - point count per cell.
- Occupancy products:
  - occupancy before/after gap-bridging,
  - low-point-count mask,
  - empty/free-cell map.
- Obstacle geometry:
  - connected-component bounding boxes,
  - component sizes,
  - mask of cells covered by kept boxes,
  - occupied cells that remained unboxed.
- Obstacle descriptors per box:
  - centroid in grid coordinates,
  - metric width and length,
  - 95th-percentile height,
  - 8-bin normalized RGB histograms per channel.
- Final accepted tuning values and BEV bound/threshold metadata.

## 6.3 Parameter Inventory

| Name | Type | Default | Unit | Meaning |
|---|---|---:|---|---|
| `--stage1-dir` | external | required | path | Stage-1 root or `frame_npz` dir |
| `--output-dir` | external | required | path | Stage-2 output root |
| `--bev-res` | tunable | `0.05` | m | Initial cell size |
| `--bev-min-count` | tunable | `5` | points/cell | Initial min points per cell |
| `--gap-length` | tunable | `1` | cells | Initial 8-neighbor bridging radius |
| `--min-obstacle-count` | tunable | `2` | cells | Initial min connected occupied cells to keep bbox |
| `--bev-x-min` | external/tunable | `-3.5` | m | BEV X min |
| `--bev-x-max` | external/tunable | `3.5` | m | BEV X max |
| `--bev-z-min` | external/tunable | `0.0` | m | BEV Z min |
| `--bev-z-max` | external/tunable | `7.0` | m | BEV Z max |
| `--occ-height-thresh` | tunable | `0.10` | m | Occupancy threshold on `cell_height_range` |
| `--no-interactive` | tunable | false | flag | Disable first-frame 4-slider GUI |

## 6.4 Fixed Internal Constants / Rules

- Coverage check is inclusive:
  - `x in [x_min, x_max]`, `z in [z_min, z_max]`
- Grid binning:
  - `x_grid = floor(x/res)`, `y_grid = floor(z/res)`
- Per-cell reductions:
  - representative cell height is the 90th percentile of point heights in the cell
  - cell height range is max minus min point height in the cell
  - cell color is mean RGB of points in the cell
- Occupancy logic:
  - a cell is initially occupied if its height range is above the occupancy threshold
  - force free when `count < min_count`
- Gap-bridging merges nearby occupied cells (controlled by `gap_length`) before obstacle grouping.
- Connected occupied regions are grouped into obstacles, then one bounding box is drawn per kept region.
- Obstacle metrics:
  - `metric_width = n_cols * res`
  - `metric_length = n_rows * res`
  - centroid from bbox center in grid coords
  - `height_p95` (95%th percentile) from occupied cells inside bbox
  - RGB histograms: 8 bins/channel on `[0,1]`, channel-normalized
- Empty/free map is the complement of final bridged occupancy.
- Interactive slider ranges:
  - `Resolution(cm): [1,20]`
  - `MinCount: [1,100]`
  - `GapLength: [0,20]`
  - `MinObstacleCount: [1,500]`

## 7) Stage-3 (`depth_rgb_stage3`)

Entrypoint: `depth_rgb_stage3/main.py`

Purpose:

- Consume Stage-2 obstacle detections (bbox, centroid, size, height) frame by frame.
- For every previous-frame track, first build a propagated candidate by linearly moving its centroid with previous velocity (and carrying previous box size).
- Compare each current detection against those propagated candidates using a feature vector, then choose the best valid match (`cosine > threshold` and `IoU > 0`).
- Use matched detections as KF measurements to update a 6D track state (`x,y,vx,vy,ax,ay`); create new tracks when no valid match exists.
- Support one-to-many branching (`4a`, `4b`, ...), apply geometry jitter-lock when history is long enough, and output both raw-detection and KF-centered boxes.

## 7.1 Inputs

- Stage-2 output root (expects `bev/`) or direct `bev` dir.

## 7.2 Outputs

Inside `<stage3_output>/`:

- `tracks_npz/frame_XXXXXX.npz`
- `tracks_png/frame_XXXXXX.png`
- `stage3_config.npz`

`tracks_npz` includes:

- Raw-detection and KF-centered bounding boxes/centroids.
- Assigned track ID for each current obstacle, and its parent linkage (if matched from previous frame).
- Match quality values (cosine similarity and box-overlap score).
- Full KF state and covariance, plus velocity/acceleration components.
- Current obstacle geometry (metric width, metric length, 95th-percentile height).
- Propagated previous-frame track candidates and the previous tracks that remained unmatched.
- Per-obstacle history length and whether geometry jitter-lock was applied this frame.

## 7.3 Parameter Inventory

| Name | Type | Default | Unit | Meaning |
|---|---|---:|---|---|
| `--stage2-dir` | external | required | path | Stage-2 root or `bev` dir |
| `--output-dir` | external | required | path | Stage-3 output root |
| `--cos-thresh` | tunable | `0.6` | cosine | Valid match lower bound |
| `--dt` | external/tunable | `0.037` | s | Frame period for propagation/KF |

## 7.4 Fixed Internal Constants / Rules

- Detection feature vector uses forward position and right position (right position is shifted by grid origin).
- Matching:
  - valid iff `cosine > cos_thresh` and `IoU > 0`
  - greedy best per detection
  - track reuse allowed
- KF model:
  - state: `[x,y,vx,vy,ax,ay]`
  - `P0 = 0.5 * I`
  - `Q = diag([0.5]*6)`
  - `R = diag([0.5]*6)`
  - constant-acceleration transition matrix
- Propagation used for matching:
  - linear step with velocity: `x + vx*dt`, `y + vy*dt`
- Measurement build:
  - position from current detection
  - velocity/acceleration from history with `k=min(len(history),10)`; fallback to prior state terms
- Geometry jitter lock:
  - apply only when `history_len > 20`
  - if all relative changes in width/length/height are `<= 0.4`, lock geometry to previous frame values
- New tracks:
  - numeric IDs (`1`, `2`, ...)
  - initial state `[x,y,0,0,0,0]`
- Parent with multiple matches branches to suffixes:
  - `a, b, ... z, aa, ab, ...`
- Previous-track memory is one-frame only:
  - `prev_tracks = cur_tracks` per iteration

## 8) Stage-4 (`depth_rgb_stage4`)

Entrypoint: `depth_rgb_stage4/main.py`

Purpose:

- Consume Stage-3 tracked obstacles with KF centroids, velocities, and history signals.
- First apply hard gates: very short history or very low speed is immediately labeled static.
- For remaining candidates, run a trajectory continuity filter on recent centroid history: build displacement vectors and compare consecutive direction changes.
- Dynamic tracks are expected to show ordered motion (smaller average turning angle), while static/noisy jitter tends to create random direction changes (larger angles).
- Save per-track dynamic/static labels with human-readable reasons and diagnostics used in the decision.

## 8.1 Inputs

- Stage-3 output root (expects `tracks_npz/`) or direct `tracks_npz` dir.

## 8.2 Outputs

Inside `<stage4_output>/`:

- `dyncls_npz/frame_XXXXXX.npz`
- `dyncls_png/frame_XXXXXX.png`
- `stage4_config.npz`

`dyncls_npz` includes:

- Track IDs with KF boxes/centroids/velocities.
- Dynamic/static decision for each track.
- Reason when classified static.
- Continuity diagnostics:
  - average turning angle,
  - speed magnitude,
  - effective history length,
  - number of displacement vectors and angles used.
- Metric width/length carried forward.

## 8.3 Parameter Inventory

| Name | Type | Default | Unit | Meaning |
|---|---|---:|---|---|
| `--stage3-dir` | external | required | path | Stage-3 root or `tracks_npz` dir |
| `--output-dir` | external | required | path | Stage-4 output root |
| `--k` | tunable | `10` | frames | Sliding window length |
| `--n` | tunable | `2` | frames | Frame-step between displacement vectors |
| `--min-history` | tunable | `5` | frames | Minimum history before attempting classification |
| `--speed-thresh` | tunable | `0.15` | grid_units/s | Minimum KF speed before continuity check |
| `--dynamicity-thresh-deg` | tunable | `30.0` | deg | Dynamic if avg angle < threshold |

## 8.4 Fixed Internal Constants / Rules

- Classification order:
  1. If history too short -> static immediately.
  2. If speed too low -> static immediately.
  3. Else continuity angle test.
- Continuity computation:
  - use most recent `m=min(k,len(history))`
  - displacement vectors `V_i = F_{i+n} - F_i`
  - angles between consecutive vectors via dot-product arccos
  - `avg_angle_deg` compared to threshold
- Reasons include:
  - `history_lt_*`
  - `speed_lt_*`
  - `insufficient_window`
  - `degenerate_vectors`
  - `avg_angle_lt_*` / `avg_angle_ge_*`
- Branch tracks inherit parent history if parent ID exists.
- Internal history buffer length:
  - `hist_max = max(k, min_history_for_attempt, 50)`

## 9) Stage-5 (`depth_rgb_stage5`)

Entrypoint: `depth_rgb_stage5/main.py`

Purpose:

- Consume Stage-4 outputs and keep only tracks currently labeled dynamic.
- Predict each dynamic track forward in time with linear velocity rollout over the configured horizon.
- Map that horizon to the nearest future frame index and render predicted boxes at that target frame together with the current boxes.
- Reconstruct predicted bbox size from track geometry (fallback to cell span when needed).
- Discard predictions if the track is absent at target frame, and save both overlays and per-frame prediction records.

## 9.1 Inputs

- Stage-4 output root (expects `dyncls_npz/`) or direct `dyncls_npz` dir.

## 9.2 Outputs

Inside `<stage5_output>/`:

- `pred_npz/frame_XXXXXX.npz`
- `pred_png/frame_XXXXXX.png`
- `stage5_config.npz`

`pred_npz` includes:

- Current-frame track IDs and their current bounding boxes.
- Predicted track IDs and predicted bounding boxes rendered on this frame.
- Source frame index used for each shown prediction.
- Predictions discarded because the track did not exist at the target frame.

## 9.3 Parameter Inventory

| Name | Type | Default | Unit | Meaning |
|---|---|---:|---|---|
| `--stage4-dir` | external | required | path | Stage-4 root or `dyncls_npz` dir |
| `--output-dir` | external | required | path | Stage-5 output root |
| `--prediction-horizon` | tunable | `0.1` | s | Linear prediction horizon |
| `--dt` | external/tunable | `0.037` | s | Used for nearest target frame mapping |

## 9.4 Fixed Internal Constants / Rules

- Predict only tracks with `is_dynamic=True`.
- Linear prediction:
  - `x_pred = x + vx * horizon` (in `x_grid`)
  - `y_pred = y + vy * horizon` (in `y_grid`)
- Target frame offset:
  - `delta_frames = max(1, round(horizon / dt))`
- Prediction displayed only if predicted track ID exists at target frame; else recorded as discarded.
- Pred bbox reconstruction:
  - preferred from metric width/length using the current frame's inferred grid mapping
  - fallback uses source bbox spans in cells
- Stage-5 PNG colors:
  - current bbox: black
  - predicted bbox: purple

## 10) Canonical Commands (Stage-by-Stage)

Example sequence:

```bash
# Stage-1
python global_map/new/depth_rgb_stage1/main.py \
  --rgb-dir <rgb_dir> \
  --depth-dir <depth_dir> \
  --output-dir <out_stage1> \
  --fx <fx> --fy <fy> --cx <cx> --cy <cy> \
  --pitch-down-deg <pitch_deg> \
  --roll-deg <roll_deg> \
  --camera-height-m <h_cam_m>

# Stage-2
python global_map/new/depth_rgb_stage2/main.py \
  --stage1-dir <out_stage1> \
  --output-dir <out_stage2>

# Stage-3
python global_map/new/depth_rgb_stage3/main.py \
  --stage2-dir <out_stage2> \
  --output-dir <out_stage3>

# Stage-4
python global_map/new/depth_rgb_stage4/main.py \
  --stage3-dir <out_stage3> \
  --output-dir <out_stage4>

# Stage-5
python global_map/new/depth_rgb_stage5/main.py \
  --stage4-dir <out_stage4> \
  --output-dir <out_stage5>
```

## 11) Notes

- This folder is code-self-contained for Stage1-5; runtime still needs Python packages listed above.
