# object_detection_tracking

ROS 2 (Jazzy) camera perception for a TurtleBot3:

- **YOLOv5 object detection** (ONNX via OpenCV DNN, no PyTorch needed)
- **LiDAR–camera fusion** with [`scan_detection_fusion`](https://github.com/HexboxRC/scan_detection_fusion): detected objects get a distance and a position on the map
- **RViz2 view** of the camera, LiDAR, detections and fused objects
- **AprilTag tracking** with trajectory plots

Every node runs **headless** (no monitor needed, works over SSH). GUI windows are optional.

---

## 1. Install

### Dependencies

```bash
sudo apt install ros-jazzy-vision-msgs ros-jazzy-cv-bridge ros-jazzy-tf2-ros \
                 ros-jazzy-rviz2 python3-opencv python3-numpy python3-matplotlib
sudo apt install ros-jazzy-scan-detection-fusion   # or build it from source, see its README
pip install pupil-apriltags                        # only for the AprilTag nodes
```

### YOLO model

The detector loads `~/turtlebot3/yolov5s_<input_size>.onnx` by default
(`yolov5s_320.onnx` for the default `input_size:=320`). Put the file there, or
pass `model_path:=/path/to/model.onnx`.

### Build

```bash
cd ~/turtlebot3                      # the workspace that contains this package
colcon build --packages-select object_detection_tracking
source install/setup.bash
```

> **ROS_DOMAIN_ID:** every terminal (robot bringup, this package, RViz on a PC)
> must use the **same** `ROS_DOMAIN_ID`, otherwise the nodes cannot see each other.
> Check with `echo $ROS_DOMAIN_ID`.

---

## 2. Quick start: LiDAR + camera fusion in RViz

**Terminal 1: robot** (LiDAR on `/scan`, odometry, robot model)

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_bringup robot.launch.py
```

**Terminal 2: camera + detector + fusion + RViz**

```bash
source ~/turtlebot3/install/setup.bash
ros2 launch object_detection_tracking fusion_launch.py rviz:=true
```

Leave out `rviz:=true` to run without RViz on the robot, then view it from a PC
(same `ROS_DOMAIN_ID`, package built there too):

```bash
ros2 launch object_detection_tracking fusion_rviz.launch.py
```

> Run only **one** fuser. Do not also start `ros2 run scan_detection_fusion fuser_node`
> separately: two fusers publish conflicting results on `/detected_objects`.

### What you see in RViz

| Display | Meaning |
| --- | --- |
| White points | LiDAR scan |
| Grey wedge | Camera field of view, drawn from `camera_link` |
| Coloured wedge + label | One YOLO detection: the bearing range where the fuser looks for LiDAR points |
| Green cylinder + "label / distance" | Fused object (detection matched with LiDAR) |
| Orange outline | Object footprint (for Nav2 obstacle layers) |
| Image panel | Camera frame with YOLO boxes |

When a coloured wedge appears but no green cylinder:
- the wedge points **at** the object's LiDAR points: the object is outside 0.2–6 m, or
  it's below or above the LiDAR's scan height (e.g. a cup on a table)
- the wedge points **next to** the object: calibrate the camera (section 3)

### Using SLAM or AMCL

By default fused objects are placed in the `odom` frame (bringup alone is
enough). With a map running (Cartographer, SLAM Toolbox, Nav2/AMCL):

```bash
ros2 launch object_detection_tracking fusion_launch.py rviz:=true map_frame:=map
```

---

## 3. Camera mounting and calibration

The camera is added to the TF tree as `camera_link`, attached to `base_link`.
The defaults assume a camera on the **front edge of the Raspberry Pi deck** of
a TurtleBot3 Burger, looking straight ahead:

| Argument | Default | Meaning |
| --- | --- | --- |
| `cam_x` | `0.04` | metres forward of `base_link` (wheel axle) |
| `cam_y` | `0.0` | metres to the left |
| `cam_z` | `0.11` | metres above `base_link` |
| `cam_yaw` | `0.0` | radians, + = turned left |
| `cam_pitch` | `0.0` | radians, + = tilted down |
| `hfov_deg` | `62.2` | camera horizontal field of view (Pi Camera v2 = 62.2, many USB webcams ≈ 60–70) |

Measure your robot and pass the values, e.g.:

```bash
ros2 launch object_detection_tracking fusion_launch.py rviz:=true \
  cam_x:=0.05 cam_z:=0.10 hfov_deg:=60.0
```

**Check:** stand a person or a chair in front of the robot. The coloured wedge in
RViz should cover that object's LiDAR points.
- Wedge shifted sideways: adjust `cam_yaw` (e.g. `0.05` ≈ 3°).
- Wedge too wide or narrow for the object: adjust `hfov_deg`.

---

## 4. Other launch files

### Detection only (no LiDAR)

```bash
ros2 launch object_detection_tracking detection_launch.py
ros2 launch object_detection_tracking detection_launch.py gui:=true   # OpenCV window
```

### AprilTag trajectory

```bash
ros2 launch object_detection_tracking leg_traj_plot.launch.py
ros2 launch object_detection_tracking leg_traj_plot.launch.py output_dir:=~/my_plots gui:=true
```

Saves a PNG plot of the tracked tag every 15 s to `output_dir` (default `~/leg_plots`).

### All `fusion_launch.py` arguments

| Argument | Default | Description |
| --- | --- | --- |
| `rviz` | `false` | start RViz2 with the fusion view |
| `gui` | `false` | OpenCV window with detections (needs a display) |
| `map_frame` | `odom` | `odom` with bringup only, `map` with SLAM/AMCL |
| `width`, `height` | `320`, `240` | camera image size |
| `hfov_deg` | `62.2` | camera horizontal field of view |
| `cam_x/y/z/yaw/pitch` | see section 3 | camera mounting |
| `camera_frame` | `camera_link` | camera TF frame name |
| `scan_topic` | `/scan` | LiDAR topic |
| `conf_threshold` | `0.4` | YOLO confidence threshold |
| `estimator` | `adaptive` | range estimator: `q1`, `median`, `mean`, `trimmed_mean`, `adaptive` |
| `use_tracker` | `true` | print detections and fused objects in the terminal |

---

## 5. Nodes and topics

| Executable | Subscribes | Publishes |
| --- | --- | --- |
| `camera_publisher` | camera device | `/camera/image_raw`, `/camera/camera_info` |
| `object_detector` | `/camera/image_raw` | `/detections` (`vision_msgs/Detection2DArray`), `/detections/text`, `/detections/image` |
| `fuser_node` *(scan_detection_fusion)* | `/scan`, `/detections`, `/camera/camera_info`, TF | `/detected_objects` (JSON), `/object_markers`, `/object_footprints` |
| `fusion_visualizer` | `/detections`, `/camera/camera_info`, `/object_footprints` | `/fusion_viz/markers` |
| `object_tracker` | `/detections`, `/detected_objects` | terminal log |
| `apriltag_detector` | `/camera/image_raw` | `/apriltag/centers`, `/apriltag/image` |
| `apriltag_plotter` | `/apriltag/centers` | PNG files |

Detections use **COCO class names** as `class_id` (`person`, `chair`, `couch`, `tv`,
`bed`, ...). These are the labels `scan_detection_fusion` uses for object sizes.

Each node can also be run on its own, e.g.:

```bash
ros2 run object_detection_tracking camera_publisher --ros-args -p hfov_deg:=60.0
ros2 run object_detection_tracking object_detector --ros-args -p conf_threshold:=0.3
```

### Fused output format (`/detected_objects`)

```json
{
  "timestamp": 1794991228.48,
  "pose_source": "tf",
  "robot_pose": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0},
  "objects": [
    {"label": "person", "distance": 1.52, "map_x": 1.48, "map_y": 0.31, "...": "..."}
  ]
}
```

`pose_source: "none"` means the fuser cannot find TF `map_frame → base_footprint`:
use `map_frame:=odom` or start SLAM/AMCL.

---

## 6. Headless operation

- GUI windows are **off by default** (`gui:=false`, parameters `show_window` /
  `display`). If a window is requested but no display is available, the node
  logs a warning and continues without it.
- Annotated camera frames are always available as topics (`/detections/image`,
  `/apriltag/image`). View them with RViz or
  `ros2 run rqt_image_view rqt_image_view /detections/image`.
- `apriltag_plotter` writes PNG files only (matplotlib `Agg` backend).

---

## 7. Troubleshooting

Run these in order while the system is running. The first one that shows
nothing is where the problem is.

```bash
ros2 topic echo /detections/text            # 1. does YOLO detect anything?
ros2 topic hz /scan                         # 2. is the LiDAR publishing?
ros2 topic echo /detected_objects --field data   # 3. fused objects
ros2 topic info /detected_objects           # 4. "Publisher count" must be 1
```

| Symptom | Fix |
| --- | --- |
| 1 is empty | Point the camera at a person or chair; try `conf_threshold:=0.25`; check the image with `rqt_image_view /detections/image` |
| 2 is empty | Start `turtlebot3_bringup`; check `ROS_DOMAIN_ID` is the same in every terminal |
| `"objects": []` while 1 and 2 work | Object out of 0.2–6 m or not at LiDAR height; check the wedge in RViz and the camera calibration (section 3) |
| Results jump between two positions | Two fusers are running. Stop the extra `fuser_node` |
| `pose_source: "none"` / nothing in RViz | Use `map_frame:=odom`, or set RViz's fixed frame to a frame that exists |
| `Failed to open camera` | Another process holds the camera: `fuser -v /dev/video0` |
| `YOLO ONNX model not found` | Place `yolov5s_320.onnx` in `~/turtlebot3` or set `model_path` |
