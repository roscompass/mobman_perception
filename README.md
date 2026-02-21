# mobman_perception

ROS 2 Humble package for **ArUco marker detection with RGB-D depth fusion**. Detects ArUco markers in RGB camera images and fuses with depth sensor measurements for precise 3D pose estimation, publishing results as TF transforms for downstream manipulation tasks.

## Algorithm Overview

Traditional ArUco pose estimation relies solely on OpenCV's `solvePnP` which estimates depth (Z) from marker corner geometry. This approach suffers from **Z-axis jitter** and scale sensitivity, especially at larger distances.

This package replaces the Z estimation with a **depth sensor fusion** approach:

```
┌──────────────────────────────────────────────────────────────┐
│                 RGB-D Fusion Pipeline                         │
│                                                              │
│  RGB Image ──→ ArUco Detection ──→ 2D Corner Pixels          │
│                    (OpenCV)           │                       │
│                                      ├──→ Center Pixel (u,v) │
│                                      │                       │
│  Depth Image ──→ Depth Sampling ──→ Z = depth[v, u]          │
│                                      │                       │
│  Pinhole Model ──→ X = (u-cx)*Z/fx   │                       │
│                    Y = (v-cy)*Z/fy   ─┤                      │
│                                      │                       │
│  OpenCV rvec ──→ Rotation (Quat) ────┤                       │
│                                      ▼                       │
│                              TF Transform                    │
│                     (aruco_box_{id} → camera_frame)          │
└──────────────────────────────────────────────────────────────┘
```

### Key Steps

1. **2D Detection (RGB):** Detect ArUco markers using `cv2.aruco.detectMarkers()` with `DICT_6X6_250` dictionary
2. **Center Pixel Calculation:** Average 4 corner pixel coordinates to find marker center `(u, v)`
3. **Depth Sampling:** Read depth value `Z` from depth image at center pixel
4. **3D Reconstruction:** Apply pinhole camera model: `X = (u - cx) × Z / fx`, `Y = (v - cy) × Z / fy`
5. **Rotation from OpenCV:** Use `estimatePoseSingleMarkers()` for rotation vector only (not translation)
6. **TF Broadcast:** Publish pose as `TransformStamped` with `aruco_box_{id}` child frame

### Fallback Behavior

If the depth value at the marker center is invalid (`NaN`, `inf`, or ≤ 0), the node falls back to pure OpenCV pose estimation for that marker.

## Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/cam1/depth_camera/image` | `sensor_msgs/Image` | RGB image (BGR8) |
| `/cam1/depth_camera/depth_image` | `sensor_msgs/Image` | Depth image (32FC1, meters) |
| `/cam1/depth_camera/camera_info` | `sensor_msgs/CameraInfo` | Camera intrinsic parameters |

> Topics are time-synchronized using `message_filters.ApproximateTimeSynchronizer` with 100ms slop.

## Published Data

| Output | Type | Description |
|--------|------|-------------|
| TF: `aruco_box_{id}` | `tf2_ros/TransformBroadcaster` | Marker pose relative to `cam1/optical_frame` |

## Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `rgb_topic` | `/camera/image_raw` | RGB image topic |
| `depth_topic` | `/camera/depth_image` | Depth image topic |
| `camera_info_topic` | `/camera/camera_info` | Camera info topic |
| `marker_size` | `0.05` | ArUco marker physical size (meters) |
| `sync_queue_size` | `10` | Time sync buffer size |
| `sync_slop` | `0.1` | Time sync tolerance (seconds) |

## Dependencies

```bash
sudo apt install \
  ros-humble-cv-bridge \
  ros-humble-message-filters \
  ros-humble-tf2-ros \
  python3-opencv \
  python3-numpy \
  python3-scipy
```

## Build

```bash
cd ~/swarm_ws
colcon build --packages-select mobman_perception
source install/setup.bash
```

## Usage

### Launch with defaults
```bash
ros2 launch mobman_perception aruco_fusion.launch.py
```

### Launch with custom topics (for Gazebo simulation)
```bash
ros2 launch mobman_perception aruco_fusion.launch.py \
    rgb_topic:=/cam1/depth_camera/image \
    depth_topic:=/cam1/depth_camera/depth_image \
    camera_info_topic:=/cam1/depth_camera/camera_info \
    marker_size:=0.2
```

### Run node directly
```bash
ros2 run mobman_perception aruco_fusion_node
```

### Verify TF output
```bash
# List ArUco marker frames
ros2 run tf2_ros tf2_echo cam1/optical_frame aruco_box_0

# View TF tree
ros2 run tf2_tools view_frames
```

## Integration with Mobile Manipulation

This package provides the perception layer for the pick-and-place pipeline:

1. **`mobman_perception`** detects ArUco markers on objects → publishes TF frames (`aruco_box_{id}`)
2. **`mobman_bringup`** Task Action Server looks up ArUco TF frames → uses poses for MoveIt2 pick planning

The action server's `pick` task type calls `_get_pose_from_tf('aruco_box_{id}')` to retrieve the marker's 3D pose in the planning frame for grasp execution.

## Visualization

The node displays a live OpenCV window (`ArUco RGB-D Fusion`) showing:
- Detected marker boundaries (green)
- Marker center point (magenta circle)
- X/Y axis overlay (red/green lines)
- ID, depth value, and pose source label per marker

## License

Apache License 2.0

## Maintainer

**Viswa Teja Bottu** — vss.viswatejabottu@gmail.com
