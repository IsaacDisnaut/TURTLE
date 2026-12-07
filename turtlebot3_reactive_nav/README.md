# turtlebot3_reactive_nav

Reactive obstacle avoidance สำหรับ TurtleBot3 บน Nav2 (ROS 2 Jazzy)

- **เลือก local controller ได้**: `controller:=dwb` หรือ `controller:=mppi`
- **EKF localization**: fuse wheel odometry + IMU gyro → `/odometry/filtered` และ TF `odom → base_footprint`
  (`ekf:=custom` เป็น EKF ที่เขียนเอง, `ekf:=robot_localization`, หรือ `ekf:=none`)
- **Velocity PID**: closed-loop บนความเร็วเชิงเส้นและเชิงมุม ก่อนส่งเข้า `/cmd_vel`
- Global localization ยังเป็น AMCL (`map → odom`) เหมือน `turtlebot3_navigation2`

## Architecture

```
            /scan ─────────────┬──────────────────────────┬──────────────┐
                               ▼                          ▼              ▼
 goal ─► bt_navigator ─► planner_server ─► controller_server ─► velocity_smoother ─► collision_monitor
         (global costmap)                 [DWB | MPPI]                              (stop / slowdown / approach)
                                          (local costmap 10 Hz)                            │ cmd_vel_ref
                                                                                           ▼
 /odom ──┐                                                                           velocity_pid ─► /cmd_vel ─► turtlebot3_node
 /imu  ──┴─► EKF ─► /odometry/filtered ──────────────────────(feedback)──────────────────┘
              └──► TF odom→base_footprint          AMCL ──► TF map→odom
```

ชั้นการหลบสิ่งกีดขวางแบบ reactive มี 3 ชั้น:
1. **Local costmap** (rolling window 3x3 m, อัปเดต 10 Hz จาก lidar): สิ่งกีดขวางใหม่โผล่ในแผนที่ทันที
2. **Local controller**: DWB (critic `BaseObstacle`/`ObstacleFootprint`) หรือ MPPI (`CostCritic`) เลือก trajectory ที่หลบ
3. **Collision monitor**: ทำงานตรงจาก `/scan` ไม่ผ่าน costmap → `PolygonStop` หยุด, `PolygonSlow` ลดความเร็ว 40%, `FootprintApproach` ลดความเร็วถ้าจะชนภายใน 1.2 s

PID ไม่หน่วงคำสั่งหยุด: ถ้า reference เป็นศูนย์ (เช่น collision monitor สั่ง STOP) PID จะส่ง 0 ทันทีและ reset integrator

## Build

```bash
cd ~/turtlebot3_ws/src   # หรือ workspace ที่มี repo นี้
colcon build --symlink-install --packages-up-to turtlebot3_reactive_nav
source install/setup.bash
```

`turtlebot3_node` ใน repo นี้ถูกแก้ให้ส่ง covariance ใน `/odom` แล้ว (สำหรับ `robot_localization`)
ให้ build ใหม่บนหุ่นด้วย: `colcon build --packages-select turtlebot3_node`

## Run (หุ่นจริง)

**บน TurtleBot3 (SBC)**: bringup ตามปกติ (แยกเอง ไม่ต้องแก้อะไร) เช่น `ros2 launch turtlebot3_bringup robot.launch.py`
driver ส่ง TF `odom→base_footprint` เอง ส่วน EKF บน PC รวม wheel + IMU แล้วส่งแค่ `/odometry/filtered`
ให้ Nav2 และเป็น feedback ของ PID (`ekf_publish_tf:=false` เป็นค่า default)

**บน PC**:

```bash
export TURTLEBOT3_MODEL=burger
# MPPI + EKF ที่เขียนเอง + PID (ค่า default)
ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py                    # map l_wall_real (default)

# DWB
ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py controller:=dwb map:=$HOME/map.yaml

# DWB + robot_localization + ไม่ใช้ PID
ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py \
    controller:=dwb ekf:=robot_localization use_pid:=false map:=$HOME/map.yaml
```

จากนั้นใน RViz กด **2D Pose Estimate** แล้ว **Nav2 Goal** เหมือน turtlebot3_navigation2

### Launch arguments

| arg | default | ค่า |
|---|---|---|
| `controller` | `mppi` | `dwb`, `mppi` |
| `ekf` | `custom` | `custom`, `robot_localization`, `none` |
| `use_pid` | `true` | `true`, `false` |
| `model` | `$TURTLEBOT3_MODEL` | `burger`, `waffle`, `waffle_pi` (กำหนด robot_radius / ความเร็วสูงสุด) |
| `map` | `maps/l_wall_real.yaml` | path ไปยัง map yaml |
| `slam` | `False` | `True` = ใช้ SLAM แทน AMCL |
| `use_sim_time` | `false` | `true` สำหรับ Gazebo |
| `rviz` | `true` | |
| `ekf_publish_tf` | `false` | `true` = EKF ส่ง TF `odom→base_footprint` เอง (ใช้เมื่อ driver ไม่ส่ง เช่นใน Gazebo) |
| `initial_pose` | (ว่าง) | `"x,y,yaw"` ให้ AMCL เริ่มที่จุดนี้ ไม่ต้องกด 2D Pose Estimate |
| `rviz_config` | (ของ turtlebot3_navigation2) | path ไฟล์ .rviz |
| `params_file` | (generated) | ใส่ไฟล์ Nav2 params เองทั้งไฟล์ (จะไม่ใช้ controller/model) |

Launch จะรวม `param/nav2_base.yaml` + `param/controllers/<controller>.yaml` + ค่าของ model
เป็นไฟล์ชั่วคราว path ของไฟล์จะแสดงใน log บรรทัดแรก

## Simulation (Gazebo)

ใช้ package `turtlebot3_reactive_sim`: โลกสร้างจาก map `l_wall_real` หรือทางเดิน 2×10 m พร้อม spawn สิ่งกีดขวางเคลื่อนที่ได้

```bash
ros2 launch turtlebot3_reactive_sim sim.launch.py controller:=mppi                 # map l_wall_real
ros2 launch turtlebot3_reactive_sim sim.launch.py world:=corridor controller:=mppi
```

ดูรายละเอียดใน `turtlebot3_reactive_sim/README.md`

## EKF (`ekf:=custom`)

State `[x, y, θ, v, ω]`, motion model unicycle, measurement:
- wheel odom: `[v, ω]` (variance `odom_v_variance`, `odom_w_variance`)
- IMU gyro: `[ω]` (`imu_w_variance`) — gyro แม่นกว่าล้อตอนเลี้ยว/ล้อลื่น
- IMU yaw (optional `use_imu_yaw: true`): `[θ]` แบบ relative กับค่าแรก

ปรับค่าที่ `param/ekf.yaml` ค่า variance เล็ก = เชื่อ sensor นั้นมาก
Reset: `ros2 service call /ekf_node/reset std_srvs/srv/Trigger`

หมายเหตุ `ekf:=robot_localization`: IMU ของ TurtleBot3 ส่ง covariance เป็น 0 ทำให้ robot_localization เชื่อ gyro มากที่สุด

## Velocity PID

```
u = kff·ref + kp·e + ki·∫e − kd·d(meas)/dt      e = ref − meas
```
- anti-windup แบบ conditional integration + จำกัด integral (`i_limit`)
- derivative บน measurement (ไม่กระชากเมื่อ reference เปลี่ยน) + low-pass
- ไม่มี reference เกิน `cmd_timeout` → ส่ง 0 ช่วงสั้นๆ แล้วหยุดส่ง (teleop ใช้ `/cmd_vel` ต่อได้)
- feedback หาย → ใช้ feed-forward อย่างเดียว

จูนสด:

```bash
ros2 param set /velocity_pid linear.kp 0.8
ros2 param set /velocity_pid angular.ki 1.5
ros2 topic echo /velocity_pid/debug   # [ref_v, meas_v, cmd_v, err_v, ref_w, meas_w, cmd_w, err_w]
```

## Tests

```bash
cd turtlebot3_reactive_nav && python3 -m pytest test/
```

## Obstacle identification (camera + YOLO + LiDAR fusion)

Tells **what** the obstacle in the robot's path is. No camera node is started: the robot
publishes `/camera/image_raw` itself (in Gazebo the bridge does).

```bash
ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py perception:=true
# or on its own next to a running navigation stack
ros2 launch turtlebot3_reactive_nav perception.launch.py
# Gazebo: camera on the burger + a person obstacle YOLO can recognise
ros2 launch turtlebot3_reactive_sim sim.launch.py perception:=true obstacle_shape:=person
```

1. `object_detector` (YOLOv5 ONNX, `object_detection_tracking`): `/camera/image_raw` -> `/detections`
2. `obstacle_identifier_node`: splits `/scan` into clusters, projects each cluster into the
   image (pinhole model, TF `base_scan -> camera_link`) and gives every YOLO box to the
   **nearest** cluster that it covers. Clusters with no box are `wall` (long) or `unknown`.
   A label is held for `label_hold_time` when YOLO misses frames.
3. Navigation fusion: if a class in `slow_classes` (person, dog, ...) is in the path within
   `slow_distance`, a `nav2_msgs/SpeedLimit` on `/speed_limit` limits the controller to
   `slow_percent` %; it is removed when the path is clear.

| Topic | Type | Content |
| --- | --- | --- |
| `/obstacle_ahead` | `std_msgs/String` (JSON) | nearest obstacle in the path: `label`, `confidence`, `distance`, `bearing_deg`, `source` (camera / memory / lidar) + all clusters in view |
| `/obstacles/labeled` | `vision_msgs/Detection3DArray` | every labelled cluster (base frame) |
| `/obstacles/markers` | `visualization_msgs/MarkerArray` | RViz cylinders + labels |
| `/speed_limit` | `nav2_msgs/SpeedLimit` | slow-down near people |

```bash
ros2 topic echo /obstacle_ahead --field data
```

Camera mounting: the robot publishes TF `base_link -> camera_link` (0.04, 0, 0.11). In Gazebo
(or with `camera_tf:=true`) the launch publishes it from `cam_x/cam_y/cam_z/cam_yaw`
(default 0.04, 0, 0.11, 0). Without `/camera/camera_info`, `hfov_deg` (62.2) and `width`
(320) set the projection. Parameters: `param/obstacle_identifier.yaml`.
Limits: a 2D LiDAR only sees objects at its scan height (~0.17 m), and only the
horizontal image axis is used.

### Semantic object map (labels that stay on the map)

`semantic_map_node` (started by `perception.launch.py`, `semantic_map:=true` by default)
moves every camera-labelled obstacle into the `map` frame and remembers it:
"bottle #3 at (2.00, 1.97)", "chair #4 at (...)".

- **Confirmed** after 3 camera sightings (`min_observations`), so one wrong YOLO frame never
  reaches the map. Position is a running average; the label is a score-weighted vote.
- **Removed** when the LiDAR sees through the object's position for `max_misses` scans
  (it was moved away). LDS "no return" (0) counts as no evidence.
- **People / animals** (`dynamic_classes`) are not remembered: gone 2 s after last seen.
- `wall` / `unknown` clusters are not stored (the occupancy map already has them).

```bash
ros2 topic echo /semantic_map/objects --field data --qos-durability transient_local
ros2 service call /semantic_map/save  std_srvs/srv/Trigger
ros2 service call /semantic_map/clear std_srvs/srv/Trigger
# keep the objects between runs (same occupancy map!)
ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py perception:=true \
    semantic_map_file:=~/.ros/semantic_map.json
```

| Topic | Type | Content |
| --- | --- | --- |
| `/semantic_map/objects` | `std_msgs/String` (JSON, transient local) | `id`, `label`, `confidence`, `x`, `y`, `size`, `observations`, `votes` |
| `/semantic_map/markers` | `visualization_msgs/MarkerArray` (transient local) | RViz: add MarkerArray, set Durability to *Transient Local* |
| `/semantic_map/detections` | `vision_msgs/Detection3DArray` | same objects in the map frame |

Needs TF `map -> base_footprint` (AMCL or SLAM); use `map_frame:=odom` without a map.
Parameters: `param/semantic_map.yaml`.

### Semantic objects as Nav2 keep-out zones (mask)

With `perception:=true`, `reactive_navigation.launch.py` adds a `nav2_costmap_2d::KeepoutFilter`
(`semantic_keepout`) to **both** costmaps, and `semantic_map_node` publishes its objects as
the filter mask (`/semantic_map/mask` + `/semantic_map/filter_info`). Each confirmed object
becomes a zone in the global (`map`) and local (`odom`) costmap:

- lethal disc of radius = object radius + class padding + `robot_radius`
  (padding: `person:0.4`, `dog/cat/bicycle:0.3`, others `mask_default_padding` 0.05 m)
- then a cost gradient over `mask_falloff` (0.3 m) so paths keep some extra distance
- removed from the costmaps as soon as the object leaves the semantic map
- `mask_ignore_classes: ['chair']` keeps a class out of the mask
- `override_lethal_cost: true`: if a zone appears on top of the robot (a person walks up),
  the robot can still drive out of it

The mask has the occupancy map's origin and size (`/map`). This is required: Jazzy's
KeepoutFilter refreshes costmap cells counted from the costmap origin when a new mask
arrives, so a small mask around the object would update the wrong area.
### Seeing it in RViz

With `perception:=true` the RViz started by `reactive_navigation.launch.py` (or the sim) gets
these displays added to its normal Nav2 config; `perception.launch.py rviz:=true` opens
`rviz/perception.rviz` (tb3_navigation2 + the same displays) for a separate PC:

| Display | Shows |
| --- | --- |
| Obstacles (camera + LiDAR) | each LiDAR cluster's outline + `bottle 0.97m`; red `[AHEAD]` = in the path |
| Semantic map (labels) | blue `[map] bottle #1`: remembered objects |
| Semantic keep-out mask | the Nav2 keep-out zones (costmap colours) |
| Camera FOV + YOLO detections | camera field of view + one wedge per YOLO box (`fusion_visualizer`) |
| Camera (YOLO) | image with YOLO boxes (`/detections/image`) |

### Drive into some classes, avoid everything else (person vs the rest)

`pass_through_classes` (default `person`, comma-separated, `""` = avoid everything):

| YOLO says | What Nav2 does |
| --- | --- |
| `person` (a pass-through class) | **drives into it**: its LiDAR beams (the legs) are replaced by the background behind it in `/scan_filtered_semantic` (costmaps) and `/scan_semantic` (collision_monitor); no keep-out zone. Still slowed to 40% (`slow_classes`), so it bumps gently |
| anything else (bottle, chair, ...) | **avoids**: LiDAR obstacle + keep-out zone |
| not labelled / wall | normal LiDAR avoidance |

```bash
ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py perception:=true                          # people: drive into
ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py perception:=true pass_through_classes:=""    # avoid everything
ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py perception:=true pass_through_classes:=bottle
# Gazebo: a walking person YOLO recognises
ros2 launch turtlebot3_reactive_sim sim.launch.py perception:=true obstacle_shape:=person
```

Close up the camera only sees legs (or the person leaves its view) and YOLO stops saying
`person`. So a person label is **sticky** (`sticky_classes`): it stays on the LiDAR track as
long as the LiDAR keeps seeing it (up to `sticky_max_time` 60 s), tracks are matched in
`odom` so turning does not break them, both legs in one YOLO box get the label
(`same_object_depth`), and a leg that splits off inherits it (`inherit_radius`). Walls never
inherit or keep it (`inherit_max_extent` 0.3 m, `sticky_max_extent` 0.6 m).

Limits: only clusters the camera labelled (now, or remembered as above) and no wider
than `pass_through_max_extent` (0.5 m) are removed. Until YOLO has labelled the person, Nav2
avoids it like any obstacle. AMCL, the scan-map corrector and the semantic map keep the raw
scan. If `obstacle_identifier_node` stops, the semantic scans stop and Nav2/collision_monitor
stop the robot. The robot really touches the person: keep `slow_percent` low.
