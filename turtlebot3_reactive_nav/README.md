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
