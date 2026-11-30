# turtlebot3_reactive_sim

Gazebo Harmonic simulation สำหรับ `turtlebot3_reactive_nav`
- โลกเป็นทางเดิน: กำแพงล้อมพื้นที่สี่เหลี่ยมผืนผ้า **2 m × 10 m**
- หุ่นเริ่มที่ปลายด้าน 2 m หันไปตามแนวยาว แล้ววิ่งตรงประมาณ 10 m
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
ros2 launch turtlebot3_reactive_sim corridor_sim.launch.py                      # MPPI
ros2 launch turtlebot3_reactive_sim corridor_sim.launch.py controller:=dwb
ros2 launch turtlebot3_reactive_sim corridor_sim.launch.py auto_spawn_period:=6.0
```

1. ใน RViz ใช้ **Nav2 Goal** คลิกที่ปลายทางเดิน (ประมาณ x = 9.5)
2. ระหว่างหุ่นวิ่ง ใช้เครื่องมือ **Publish Point** (toolbar ของ RViz) คลิกตรงไหนก็ได้ในทางเดิน
   สิ่งกีดขวางจะเกิดที่จุดนั้นแล้ววิ่งข้ามทางเดิน (เข้าหาเส้นกลาง y = 0 และเลยออกไป) เป็นระยะ 1 m แล้วหายไป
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
| `controller` | `mppi` | `dwb`, `mppi` |
| `ekf` | `custom` | `custom`, `robot_localization`, `none` |
| `use_pid` | `true` | |
| `gui` | `true` | หน้าต่าง Gazebo |
| `headless_rendering` | `false` | `true` เมื่อไม่มีจอ (EGL สำหรับ GPU lidar) |
| `nav` | `true` | `false` = เปิดเฉพาะ Gazebo + bridge |
| `rviz` | `true` | |
| `x_pose`, `y_pose`, `yaw` | `0.3`, `0.0`, `0.0` | ตำแหน่งเริ่มของหุ่น |
| `obstacle_speed` | `0.3` | m/s |
| `obstacle_distance` | `1.0` | ระยะที่วิ่งก่อน despawn (m) |
| `obstacle_shape` | `cylinder` | `cylinder` (r 0.12 m) หรือ `box` |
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

แก้ขนาดทางเดิน: แก้ `worlds/corridor.sdf` แล้วสร้าง map ใหม่ด้วย
`ros2 run turtlebot3_reactive_sim make_corridor_map --out maps/corridor --length 10 --width 2`

## ผลทดสอบ (headless, สิ่งกีดขวางข้ามหน้าหุ่น 2 ตัว + วิ่งสวน 1 ตัว)

- MPPI และ DWB ถึงเป้าหมายทุกครั้ง สิ่งกีดขวางที่วิ่ง **ข้าม** ทางเดินหลบได้ ห่างผิวถึงผิว 0.15–0.43 m
- สิ่งกีดขวางที่วิ่ง **สวนตรงเข้าหาหุ่น** เฉียดมากหรือแตะกันเล็กน้อย (ช่องว่าง −0.07 ถึง +0.09 m เมื่อประมาณหุ่นเป็นวงกลม)
  เพราะ costmap และ controller ของ Nav2 มองสิ่งกีดขวางเป็นของนิ่ง ไม่ได้ทำนายความเร็ว
  collision monitor สั่งหุ่นหยุดได้ แต่หลบสิ่งที่พุ่งเข้ามาหาไม่ได้
- ทดสอบ auto-spawn ทุก 6 s (สิ่งกีดขวาง 18 ตัวในหนึ่งรอบ) หุ่นก็ยังถึงเป้า
- ทางเดินยาวที่ไม่มีจุดเด่นทำให้ AMCL ไม่แน่ใจตำแหน่งตามแนวยาวประมาณ 0.15–0.2 m หุ่นอาจหยุดก่อนเป้าเล็กน้อย
