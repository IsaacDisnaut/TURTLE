# TurtleBot3 Reactive Navigation + Camera–LiDAR Fusion

ระบบนำทางของ TurtleBot3 Burger บน ROS 2 Jazzy + Nav2 ที่หลบสิ่งกีดขวางแบบ reactive (MPPI / DWB)
และรวมข้อมูลจาก **กล้อง (YOLO)** กับ **LiDAR** เพื่อให้รู้ว่าสิ่งกีดขวางข้างหน้า *คืออะไร*
แล้วทำพฤติกรรมต่างกันตามประเภท ค่าเริ่มต้นคือ **เจอคนให้วิ่งเข้าหา อย่างอื่นให้หลบ**

| Package | หน้าที่ |
|---|---|
| [`turtlebot3_reactive_nav`](turtlebot3_reactive_nav/README.md) | Nav2 (MPPI/DWB) + EKF + velocity PID + **perception**: `obstacle_identifier` (fusion), `semantic_map` |
| [`turtlebot3_reactive_sim`](turtlebot3_reactive_sim/README.md) | Gazebo Harmonic: สนาม L-wall / ทางเดิน, กล้องบนหุ่น, spawn สิ่งกีดขวาง / คนเดิน |
| [`object_detection_tracking`](object_detection_tracking/README.md) | กล้อง (`camera_publisher`) และ YOLOv5 (`object_detector`) |
| `turtlebot3_gvd_planner` | global planner แบบ GVD (Nav2 plugin) |
| `turtlebot3_*` อื่น ๆ | package มาตรฐานของ TurtleBot3 (bringup, description, node, ...) |

รายงานและไดอะแกรม: [`docs/assignment_fusion/FRA503_AMR_camera_lidar_fusion.pdf`](docs/assignment_fusion/FRA503_AMR_camera_lidar_fusion.pdf)

---

## 1. ติดตั้ง

ต้องมี Ubuntu 24.04 + ROS 2 Jazzy

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-robot-localization \
                 ros-jazzy-ros-gz ros-jazzy-vision-msgs ros-jazzy-cv-bridge \
                 python3-opencv python3-numpy python3-scipy python3-yaml
```

โมเดล YOLO (`yolov5s_320.onnx`) อยู่ที่ root ของ repo แล้ว launch หาเจอเอง

## 2. Build

```bash
cd ~/TURTLE
colcon build --symlink-install
source install/setup.bash          # ทุก terminal (หรือใส่ใน ~/.bashrc)
```

ด้วย `--symlink-install` การแก้ไฟล์ Python, launch และ param มีผลทันทีโดยไม่ต้อง build ใหม่
ยกเว้นเพิ่มโหนดใหม่หรือแก้ `setup.py`

## 3. ตั้งค่าเครือข่าย (หุ่นจริง)

- หุ่นกับคอมพิวเตอร์ต้องใช้ `ROS_DOMAIN_ID` เดียวกัน (`export ROS_DOMAIN_ID=77`) ในทุก terminal
- `export TURTLEBOT3_MODEL=burger`
- แนะนำให้ sync นาฬิกาหุ่นกับคอมพิวเตอร์ (`chrony`) ถ้านาฬิกาไม่ตรง `collision_monitor`
  จะหยุดหุ่นสั้น ๆ ด้วยเหตุผล "invalid source"

---

## 4. ใช้งานกับหุ่นจริง

### 4.1 บนหุ่น (Raspberry Pi)

```bash
ros2 launch turtlebot3_bringup robot.launch.py                          # มอเตอร์, LiDAR, IMU
ros2 run object_detection_tracking camera_publisher                     # กล้อง -> /camera/image_raw (เฉพาะโหมด fusion)
ros2 run tf2_ros static_transform_publisher --x 0.04 --z 0.11 \
    --frame-id base_link --child-frame-id camera_link                   # ตำแหน่งกล้อง (ถ้าหุ่นยังไม่ส่ง TF นี้)
```

กล้องติดที่ด้านหน้าหุ่น หันไปทางแกน +x ถ้าติดที่อื่นให้แก้ `--x/--y/--z/--yaw` ตามที่วัดได้

### 4.2 บนคอมพิวเตอร์

**LiDAR อย่างเดียว** (หลบทุกอย่าง):
```bash
ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py
```

**Camera–LiDAR fusion** (เจอคนให้วิ่งเข้าหา อย่างอื่นให้หลบ):
```bash
ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py perception:=true
```

จากนั้นใน RViz:
1. **2D Pose Estimate** บอกตำแหน่งเริ่มของหุ่น (หรือใส่ `initial_pose:="x,y,yaw"` ตอน launch)
2. **Nav2 Goal** คลิกเป้าหมาย

เมื่อเปิด `perception:=true` RViz จะมี display เพิ่ม: ป้ายสิ่งกีดขวาง (`bottle 0.97m`, สีแดง `[AHEAD]`),
`[map] …` = วัตถุใน semantic map, keep-out mask, มุมกล้อง + box ของ YOLO และภาพจากกล้อง

ถ้าเปิด Nav2 ไว้แล้ว และอยากเปิดเฉพาะส่วน perception (หรือเปิด RViz บนเครื่องอื่น):
```bash
ros2 launch turtlebot3_reactive_nav perception.launch.py rviz:=true
```
> ต้องสั่ง Nav2 ด้วย `perception:=true` ด้วย costmap และ collision_monitor จึงจะอ่าน scan
> ที่ลบคนออก และมี keep-out filter ถ้าเปิดแค่ `perception.launch.py` จะได้แค่ป้ายและ speed limit

---

## 5. ใช้งานใน Gazebo

```bash
ros2 launch turtlebot3_reactive_sim sim.launch.py                                          # LiDAR อย่างเดียว
ros2 launch turtlebot3_reactive_sim sim.launch.py perception:=true obstacle_shape:=person  # fusion + คนเดิน
ros2 launch turtlebot3_reactive_sim sim.launch.py world:=corridor controller:=dwb
```

- **Nav2 Goal** คลิกเป้าหมาย (L-wall: ราว (2.44, −2.86))
- **Publish Point** คลิกในทางเดิน → spawn สิ่งกีดขวาง / คน วิ่งตัดหน้าหุ่น 1 m แล้วหายไป
- `obstacle_shape:=person` ใช้ mesh คนจาก Gazebo Fuel ต้องต่ออินเทอร์เน็ตครั้งแรก
- ไม่มีจอ: `gui:=false headless_rendering:=true`

---

## 6. ตัวเลือกที่ใช้บ่อย

`reactive_navigation.launch.py` (`sim.launch.py` รับ `controller` และ `perception` ส่วนที่เหลือใช้ค่าเริ่มต้น):

| Argument | ค่าเริ่มต้น | ความหมาย |
|---|---|---|
| `controller` | `mppi` | `mppi` หรือ `dwb` |
| `perception` | `false` | `true` = เปิดกล้อง + YOLO + fusion |
| `pass_through_classes` | `person` | คลาสที่ **วิ่งเข้าหา** (คั่นด้วย `,`), `""` = หลบทุกอย่าง |
| `semantic_map_file` | (ว่าง) | ไฟล์ JSON เก็บ semantic map ข้ามรอบ เช่น `~/.ros/semantic_map.json` |
| `image_topic` | `/camera/image_raw` | topic ภาพจากหุ่น |
| `map` | `maps/l_wall_real.yaml` | แผนที่ |
| `initial_pose` | (ว่าง) | `"x,y,yaw"` ตำแหน่งเริ่ม ไม่ต้องกด 2D Pose Estimate |
| `ekf`, `use_pid`, `rviz`, `slam` | | ดู [README ของ package](turtlebot3_reactive_nav/README.md) |

ตัวอย่าง:
```bash
ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py perception:=true pass_through_classes:=""          # fusion แต่หลบทุกอย่าง
ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py perception:=true pass_through_classes:=person,dog
```

ค่าละเอียดของ fusion (ระยะ, เวลาจำป้าย, ความเร็วใกล้คน ฯลฯ) อยู่ใน
`turtlebot3_reactive_nav/param/obstacle_identifier.yaml` และ `param/semantic_map.yaml`

---

## 7. ตรวจว่าทำงาน

```bash
ros2 topic hz /scan /camera/image_raw                   # เซนเซอร์ส่งข้อมูลมาไหม
ros2 topic echo /detections --field detections          # YOLO เห็นอะไร
ros2 topic echo /obstacle_ahead --field data            # สิ่งกีดขวางข้างหน้าคืออะไร ห่างเท่าไร
ros2 topic echo /speed_limit                            # ลดความเร็วใกล้คนหรือไม่
ros2 topic echo /semantic_map/objects --field data --qos-durability transient_local
ros2 service call /semantic_map/clear std_srvs/srv/Trigger   # ล้าง semantic map
```

| อาการ | สาเหตุ / วิธีแก้ |
|---|---|
| ไม่เห็น topic ของหุ่น | `ROS_DOMAIN_ID` ไม่ตรงกัน |
| `/obstacle_ahead` เป็น `unknown` ตลอด | YOLO ไม่เจออะไร (`/detections` ว่าง) หรือ TF `camera_link` ผิด ให้ดูใน RViz ว่า box ของ YOLO ทับจุด LiDAR ของวัตถุหรือไม่ |
| หุ่นยังหลบคน | กล้องต้องเห็นคนทั้งตัวก่อนอย่างน้อยครั้งหนึ่ง (~1 m ขึ้นไป), คนยืนชิดผนังจน cluster กว้างเกิน 0.5 m จะไม่ถูกลบ (ตั้งใจเพื่อความปลอดภัย) |
| หุ่นหยุดกระตุกใกล้คน | YOLO เรียกขาคนเป็นคลาสอื่น (toilet / refrigerator) ป้าย person จึงหลุด |
| keep-out zone ปลอม | YOLO ทายผิดซ้ำที่เดิม ล้างด้วย `/semantic_map/clear` |
| หยุดสั้น ๆ "invalid source" | นาฬิกาหุ่นกับคอมพิวเตอร์ไม่ตรงกัน ใช้ `chrony` |

---

## 8. บันทึกการทดลอง

```bash
ros2 bag record -s mcap -o camera_4 -a                  # บันทึกทุก topic (ใหญ่ ~1 GB/นาที เพราะมีภาพ)
```
ไฟล์ `*.mcap` ถูก ignore ใน git แล้ว ผลวิเคราะห์ของรอบ camera_1–3 อยู่ในรายงานใน `docs/assignment_fusion/`

## 9. Tests

```bash
cd turtlebot3_reactive_nav && python3 -m pytest -q test      # fusion, semantic map, EKF, PID, params
cd turtlebot3_reactive_sim && python3 -m pytest -q test
```

---

พัฒนาต่อจาก [ROBOTIS TurtleBot3](https://github.com/ROBOTIS-GIT/turtlebot3) (Apache 2.0) ·
คู่มือ TurtleBot3: <https://emanual.robotis.com/docs/en/platform/turtlebot3/overview/>
