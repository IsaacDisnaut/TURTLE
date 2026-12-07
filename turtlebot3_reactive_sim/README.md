# turtlebot3_reactive_sim

Gazebo Harmonic simulation สำหรับ `turtlebot3_reactive_nav` มี 2 โลก (`world:=`)
- **`l_wall_real`** (default): สร้างจาก map จริง `turtlebot3_reactive_nav/maps/l_wall_real`
  เป็นทางเดินรูปตัว L กว้างประมาณ 0.75 m หุ่นเริ่มที่จุด origin ของ map (0, 0) หันไปทาง +x
- **`corridor`**: กำแพงล้อมพื้นที่สี่เหลี่ยมผืนผ้า **2 m × 10 m** หุ่นเริ่มที่ปลายด้าน 2 m หันไปตามแนวยาว
- **spawn สิ่งกีดขวางเคลื่อนที่** ได้ระหว่าง navigation: สิ่งกีดขวางวิ่งเป็นเส้นตรง 1 m แล้ว despawn เอง

```
 y=+1 ┌────────────────────────────────────────────────────┐
      │                                                    │
 y= 0 │ ▶ robot (0.3, 0)            ●→ obstacle      goal ◎│ (9.5, 0)
      │                                                    │
 y=-1 └────────────────────────────────────────────────────┘
     x=0                                                 x=10
```

พิกัดของ Gazebo world ตรงกับ Nav2 `map` frame (ไฟล์ `maps/corridor.yaml` สร้างจาก geometry เดียวกัน)
AMCL เริ่มที่ตำแหน่ง spawn อัตโนมัติ ไม่ต้องกด 2D Pose Estimate

## Build

```bash
colcon build --symlink-install --packages-up-to turtlebot3_reactive_sim
source install/setup.bash
```

ต้องมี Gazebo Harmonic ซึ่งติดตั้งมากับ `ros-jazzy-ros-gz` แล้ว (ไม่ต้องใช้ `turtlebot3_simulations`)

## Run

```bash
ros2 launch turtlebot3_reactive_sim sim.launch.py                        # l_wall_real, MPPI
ros2 launch turtlebot3_reactive_sim sim.launch.py controller:=dwb
ros2 launch turtlebot3_reactive_sim sim.launch.py world:=corridor        # ทางเดิน 2x10 m
ros2 launch turtlebot3_reactive_sim corridor_sim.launch.py               # เหมือนบรรทัดบน
ros2 launch turtlebot3_reactive_sim sim.launch.py auto_spawn_period:=6.0
```

1. ใน RViz ใช้ **Nav2 Goal** คลิกปลายทาง: `l_wall_real` ลองที่ปลายล่างของทางเดินแนวตั้ง (ประมาณ 2.44, −2.86)
   ส่วน `corridor` คลิกที่ปลายทางเดิน (ประมาณ x = 9.5)
2. ระหว่างหุ่นวิ่ง ใช้เครื่องมือ **Publish Point** (toolbar ของ RViz) คลิกตรงไหนก็ได้ในทางเดิน
   สิ่งกีดขวางจะเกิดที่จุดนั้นแล้ววิ่ง**ตั้งฉากกับทิศที่หุ่นกำลังวิ่ง ตัดเข้าหาเส้นทางของหุ่น** เป็นระยะ 1 m แล้วหายไป
   ลูกศรสีส้มใน RViz (`/obstacle_paths`) แสดงเส้นทางของมัน

spawn จาก command line แบบกำหนดจุดและทิศเอง (yaw ของ orientation = ทิศที่วิ่ง):

```bash
# จุด (3.0, 0.5) วิ่งไปทาง -y (yaw = -90°)
ros2 topic pub --once /spawn_obstacle geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 3.0, y: 0.5}, orientation: {z: -0.7071, w: 0.7071}}}"

# วิ่งสวนหน้าหุ่น (yaw = 180°)
ros2 topic pub --once /spawn_obstacle geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 6.0, y: 0.0}, orientation: {z: 1.0, w: 0.0}}}"
```

### Launch arguments

| arg | default | |
|---|---|---|
| `world` | `l_wall_real` | `l_wall_real`, `corridor` |
| `controller` | `mppi` | `dwb`, `mppi` |
| `ekf` | `custom` | `custom`, `robot_localization`, `none` |
| `use_pid` | `true` | |
| `gui` | `true` | หน้าต่าง Gazebo |
| `headless_rendering` | `false` | `true` เมื่อไม่มีจอ (EGL สำหรับ GPU lidar) |
| `nav` | `true` | `false` = เปิดเฉพาะ Gazebo + bridge |
| `rviz` | `true` | |
| `x_pose`, `y_pose`, `yaw` | ตามโลก | ตำแหน่งเริ่มของหุ่น (l_wall_real: 0, 0, 0 · corridor: 0.3, 0, 0) |
| `obstacle_speed` | `0.3` | m/s |
| `obstacle_distance` | `1.0` | ระยะที่วิ่งก่อน despawn (m) |
| `obstacle_shape` | `cylinder` | `cylinder` (r 0.12 m) `box` หรือ `person` (mesh คนจาก Gazebo Fuel ให้ YOLO จำได้) |
| `perception` | `false` | `true` = กล้องบนหุ่น + YOLO + LiDAR fusion (`turtlebot3_reactive_nav/perception.launch.py`) |
| `direction_mode` | `cross` | ทิศของสิ่งกีดขวางที่คลิก: `cross` หรือ `toward_robot` |
| `auto_spawn_period` | `0.0` | > 0: spawn ข้างหน้าหุ่น 1.5 m สลับซ้าย/ขวา ทุก N วินาที |

## ทำงานอย่างไร

| ส่วน | รายละเอียด |
|---|---|
| `worlds/corridor.sdf` | กำแพงหนา 0.1 m สูง 0.5 m ล้อมพื้นที่ x 0..10, y −1..1 |
| `models/turtlebot3_burger` | SDF สำหรับ gz-sim 8: DiffDrive, LiDAR 360° 0.16–8 m 5 Hz (สเปก LDS-02), IMU 100 Hz ใช้ mesh จาก `turtlebot3_description` |
| bridge | `/clock /scan /imu /odom /joint_states` (gz→ROS), `/cmd_vel` TwistStamped (ROS→gz), service `/world/corridor/create`, `/world/corridor/remove` |
| TF | ไม่ bridge TF ของ DiffDrive ดังนั้น EKF เป็นตัวเดียวที่ส่ง `odom→base_footprint` เหมือนหุ่นจริง |
| `obstacle_spawner` | สร้าง model ที่มี plugin `VelocityControl` (`initial_linear`) วิ่งความเร็วคงที่เอง ไม่ต้องส่งคำสั่งทุกรอบ เมื่อครบ `distance/speed` วินาที (sim time) จะลบทิ้ง |

**สร้างโลกจาก map อื่น** (เช่น map ที่ทำ SLAM ใหม่): ช่อง occupied ทุกช่องกลายเป็นกำแพงสูง 0.5 m
ช่องที่ติดกันจะถูกรวมเป็นกล่องเดียว (l_wall_real: 542 ช่อง → 118 กล่อง)
```bash
ros2 run turtlebot3_reactive_sim map_to_world path/to/map.yaml --out worlds/my_map.sdf --name my_map
```
แล้วเพิ่มชื่อโลกใน `WORLDS` ของ `launch/sim.launch.py`

แก้ขนาดทางเดิน corridor: แก้ `worlds/corridor.sdf` แล้วสร้าง map ใหม่ด้วย
`ros2 run turtlebot3_reactive_sim make_corridor_map --out maps/corridor --length 10 --width 2`

## ผลทดสอบ l_wall_real (headless, เป้า (2.44, −2.86), สิ่งกีดขวางตัดหน้า 2 ตัว)

| | MPPI | DWB |
|---|---|---|
| ถึงเป้าหมาย | สำเร็จ | สำเร็จ |
| สิ่งกีดขวางในทางเดินบน (ขวางทางทั้งหมดชั่วคราว) | หุ่นรอ ห่าง 0.32 m | หุ่นรอ ห่าง 0.34 m |
| สิ่งกีดขวางในทางเดินแนวตั้ง | ห่าง 0.51 m | ห่าง 0.48 m |

ระยะวัดจากผิวสิ่งกีดขวางถึงกล่องตัวหุ่น ทางเดินกว้างแค่ 0.75 m สิ่งกีดขวาง (กว้าง 0.24 m) จึงปิดทางชั่วคราว
planner จะแจ้งว่าหาเส้นทางไม่ได้ระหว่างนั้น แล้วหุ่นรอจนสิ่งกีดขวางผ่านไปก่อนวิ่งต่อ

## ผลทดสอบ corridor (headless, สิ่งกีดขวางข้ามหน้าหุ่น 2 ตัว + วิ่งสวน 1 ตัว)

- MPPI และ DWB ถึงเป้าหมายทุกครั้ง สิ่งกีดขวางที่วิ่ง **ข้าม** ทางเดินหลบได้ ห่างผิวถึงผิว 0.15–0.43 m
- สิ่งกีดขวางที่วิ่ง **สวนตรงเข้าหาหุ่น** เฉียดมากหรือแตะกันเล็กน้อย (ช่องว่าง −0.07 ถึง +0.09 m เมื่อประมาณหุ่นเป็นวงกลม)
  เพราะ costmap และ controller ของ Nav2 มองสิ่งกีดขวางเป็นของนิ่ง ไม่ได้ทำนายความเร็ว
  collision monitor สั่งหุ่นหยุดได้ แต่หลบสิ่งที่พุ่งเข้ามาหาไม่ได้
- ทดสอบ auto-spawn ทุก 6 s (สิ่งกีดขวาง 18 ตัวในหนึ่งรอบ) หุ่นก็ยังถึงเป้า
- ทางเดินยาวที่ไม่มีจุดเด่นทำให้ AMCL ไม่แน่ใจตำแหน่งตามแนวยาวประมาณ 0.15–0.2 m หุ่นอาจหยุดก่อนเป้าเล็กน้อย
