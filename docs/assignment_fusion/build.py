"""Assignment report: camera-LiDAR fusion package for TurtleBot3 navigation (Thai, A4 PDF)."""
import shutil
from pathlib import Path

HERE = Path(__file__).parent
# figures come from the rosbag analysis (docs/camera_analysis, not in git); the copies
# committed next to this file are used when that folder is absent
for f in ('traj1.png', 'traj3.png', 'time3.png', 'compare.png'):
    src = HERE.parent / 'camera_analysis' / f
    if src.exists():
        shutil.copy(src, HERE / f)

CSS = """
@page { size: A4; margin: 15mm 15mm 15mm 15mm; }
@page wide { size: A4 landscape; margin: 10mm 12mm; }
.wide { page: wide; }
body { font-family: 'Noto Sans Thai', 'Noto Sans', sans-serif; font-size: 10pt; color: #1f2328; line-height: 1.55; }
h1 { font-size: 20pt; margin: 0 0 1mm; }
h2 { font-size: 13.5pt; margin: 6mm 0 2mm; border-bottom: 1.5px solid #d0d7de; padding-bottom: 1mm; }
h3 { font-size: 11pt; margin: 3.5mm 0 1mm; }
.sub { color: #57606a; margin-bottom: 3mm; }
table { border-collapse: collapse; width: 100%; margin: 1.5mm 0 3mm; font-size: 9pt; }
th, td { border: 1px solid #d0d7de; padding: 1mm 1.8mm; text-align: left; vertical-align: top; }
th { background: #f6f8fa; }
td.n { text-align: right; white-space: nowrap; }
code { font-family: 'Noto Sans Mono', monospace; font-size: 8.6pt; background: #f6f8fa; padding: 0 1mm; border-radius: 2px; }
pre { font-family: 'Noto Sans Mono', monospace; font-size: 8pt; background: #f6f8fa; border: 1px solid #d0d7de;
      border-radius: 3px; padding: 2mm 3mm; margin: 1.5mm 0 2.5mm; white-space: pre-wrap; line-height: 1.4; }
img { display: block; margin: 1mm auto 1mm; page-break-inside: avoid; }
table, pre, .box { page-break-inside: avoid; }
table.nodes { page-break-inside: auto; } tr { page-break-inside: avoid; }
h2, h3 { page-break-after: avoid; }
.cap { text-align: center; color: #57606a; font-size: 8.8pt; margin-bottom: 3mm; }
.box { background: #f6f8fa; border-left: 4px solid #0969da; padding: 2mm 3mm; margin: 2mm 0 3mm; }
.ok { border-left-color: #1a7f37; } .warn { border-left-color: #cf222e; }
.page { page-break-before: always; }
ul, ol { margin: 1mm 0 2mm 4mm; padding-left: 4mm; } li { margin-bottom: 0.8mm; }
.two { display: flex; gap: 4mm; } .two > div { flex: 1; }
.small { font-size: 8.8pt; color: #57606a; }
.pro { color: #1a7f37; font-weight: 600; } .con { color: #cf222e; font-weight: 600; }
"""

# Architecture diagram (inline SVG)
SVG = """
<svg viewBox="0 0 720 330" width="88%" style="display:block;margin:0 auto" xmlns="http://www.w3.org/2000/svg" font-family="Noto Sans Thai, Noto Sans" font-size="11">
 <defs><marker id="a" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">
  <path d="M0,0 L10,5 L0,10 z" fill="#57606a"/></marker></defs>
 <style>.b{fill:#fff;stroke:#57606a;stroke-width:1.2;rx:5}.s{fill:#ddf4ff;stroke:#0969da}.f{fill:#fff8c5;stroke:#9a6700}
  .n{fill:#dafbe1;stroke:#1a7f37}.l{stroke:#57606a;stroke-width:1.3;fill:none;marker-end:url(#a)}.t{font-size:9.5px;fill:#57606a}</style>
 <rect class="b s" x="10" y="20" width="130" height="44"/><text x="75" y="38" text-anchor="middle" font-weight="600">กล้อง (หุ่น)</text>
 <text x="75" y="54" text-anchor="middle" class="t">/camera/image_raw 10 Hz</text>
 <rect class="b s" x="10" y="200" width="130" height="44"/><text x="75" y="218" text-anchor="middle" font-weight="600">LiDAR LDS (หุ่น)</text>
 <text x="75" y="234" text-anchor="middle" class="t">/scan 360°, 5 Hz</text>
 <rect class="b f" x="180" y="20" width="140" height="44"/><text x="250" y="38" text-anchor="middle" font-weight="600">object_detector</text>
 <text x="250" y="54" text-anchor="middle" class="t">YOLOv5s ONNX → /detections</text>
 <rect class="b" x="180" y="200" width="140" height="44"/><text x="250" y="218" text-anchor="middle" font-weight="600">scan_filter_node</text>
 <text x="250" y="234" text-anchor="middle" class="t">→ /scan_filtered</text>
 <rect class="b f" x="360" y="95" width="160" height="82"/><text x="440" y="114" text-anchor="middle" font-weight="600">obstacle_identifier</text>
 <text x="440" y="130" text-anchor="middle" class="t">cluster LiDAR + project ลงภาพ</text>
 <text x="440" y="144" text-anchor="middle" class="t">จับคู่ box YOLO ↔ cluster</text>
 <text x="440" y="158" text-anchor="middle" class="t">ความจำป้าย (sticky person)</text>
 <rect class="b f" x="360" y="260" width="160" height="50"/><text x="440" y="280" text-anchor="middle" font-weight="600">semantic_map</text>
 <text x="440" y="296" text-anchor="middle" class="t">วัตถุถาวรใน map + keep-out mask</text>
 <rect class="b n" x="565" y="20" width="145" height="40"/><text x="637" y="37" text-anchor="middle" font-weight="600">/speed_limit</text>
 <text x="637" y="51" text-anchor="middle" class="t">controller_server ช้าลง 40%</text>
 <rect class="b n" x="565" y="80" width="145" height="52"/><text x="637" y="97" text-anchor="middle" font-weight="600">/scan_filtered_semantic</text>
 <text x="637" y="111" text-anchor="middle" class="t">/scan_semantic (ไม่มีคน)</text>
 <text x="637" y="124" text-anchor="middle" class="t">→ costmaps, collision_monitor</text>
 <rect class="b n" x="565" y="150" width="145" height="40"/><text x="637" y="167" text-anchor="middle" font-weight="600">/obstacle_ahead</text>
 <text x="637" y="181" text-anchor="middle" class="t">JSON + RViz markers</text>
 <rect class="b n" x="565" y="260" width="145" height="50"/><text x="637" y="279" text-anchor="middle" font-weight="600">/semantic_map/mask</text>
 <text x="637" y="295" text-anchor="middle" class="t">KeepoutFilter ใน costmap</text>
 <path class="l" d="M140,42 H178"/><path class="l" d="M140,222 H178"/>
 <path class="l" d="M320,42 C345,42 340,115 358,118"/><text x="335" y="80" class="t">box + คลาส</text>
 <path class="l" d="M320,222 C345,222 340,160 358,158"/><text x="325" y="198" class="t">ระยะ</text>
 <path class="l" d="M520,110 C545,110 540,40 563,40"/><path class="l" d="M520,128 H563"/>
 <path class="l" d="M520,150 C545,150 545,170 563,170"/>
 <path class="l" d="M440,177 V258"/><text x="446" y="222" class="t">/obstacles/labeled</text>
 <path class="l" d="M520,285 H563"/>
 <path class="l" d="M320,230 C460,250 520,190 563,118"/>
</svg>
"""

h = [f'<!doctype html><html lang="th"><head><meta charset="utf-8"><title>Camera-LiDAR fusion navigation</title><style>{CSS}</style></head><body>']
h.append('<h1>Camera–LiDAR Fusion สำหรับการนำทาง TurtleBot3</h1>')
h.append('<div class="sub">FRA503 AMR · Assignment ข้อ 1 · ROS 2 Jazzy, Nav2 (MPPI), YOLOv5s · '
         'โค้ด: github.com/IsaacDisnaut/TURTLE branch <code>feature/reactive-nav-sim</code> (commit f0532de) · '
         'package <code>turtlebot3_reactive_nav</code></div>')

# 1 overview
h.append('<h2>1. โจทย์และสิ่งที่ทำ</h2>')
h.append('<p>พัฒนา package ที่รวมข้อมูลจาก<b>กล้อง</b> (บอกว่าสิ่งกีดขวาง<i>คืออะไร</i>) กับ <b>LiDAR</b> (บอกว่าสิ่งกีดขวาง<i>อยู่ที่ไหน ห่างเท่าไร</i>) '
         'แล้วนำผลไปเปลี่ยนพฤติกรรมการนำทางของ Nav2 ตามประเภทของสิ่งกีดขวาง ในงานนี้ตั้งกติกาว่า '
         '<b>"เจอคนให้วิ่งเข้าหา สิ่งอื่นให้หลบ"</b> (ปรับได้ด้วย <code>pass_through_classes</code>) ซึ่งระบบ LiDAR อย่างเดียวทำไม่ได้ '
         'เพราะ LiDAR ไม่รู้ว่าจุดที่เห็นเป็นคนหรือผนัง</p>')
h.append('<div class="box ok">ผลการทดลองบนหุ่นจริง 3 รอบ: ถึงเป้าหมายทุกรอบ หุ่นแยกคนออกจากสิ่งกีดขวางอื่นได้ และวิ่งเข้าหาคนจนห่างเพียง 0.09–0.10 m '
         'ขณะที่ยังหลบผนังและวัตถุอื่นตามปกติ</div>')
h.append('<table><tr><th>ไฟล์</th><th>หน้าที่</th></tr>'
         '<tr><td><code>obstacle_fusion.py</code></td><td>คณิตศาสตร์ของ fusion ล้วน ๆ (ไม่พึ่ง ROS จึงทดสอบ unit test ได้): แบ่ง cluster, ฉายลงภาพ, จับคู่, ความจำป้าย, ลบลำแสง</td></tr>'
         '<tr><td><code>obstacle_identifier_node.py</code></td><td>ROS node: รับ /scan, /detections, /camera/camera_info, TF → ส่ง /obstacle_ahead, /obstacles/labeled, markers, /speed_limit, scan แบบ semantic</td></tr>'
         '<tr><td><code>semantic_map.py</code>, <code>semantic_map_node.py</code></td><td>จำวัตถุที่มีป้ายเป็นตำแหน่งใน map frame และสร้าง keep-out mask ให้ Nav2</td></tr>'
         '<tr><td><code>perception.launch.py</code>, <code>param_utils.py</code></td><td>เปิด YOLO + node ทั้งหมด และแก้ parameter ของ Nav2 ให้ใช้ผล fusion เมื่อสั่ง <code>perception:=true</code></td></tr>'
         '<tr><td><code>test_obstacle_fusion.py</code>, <code>test_semantic_map.py</code></td><td>unit test 54 ข้อ (ผ่านทั้งหมด)</td></tr></table>')

# 2 architecture
h.append('<h2>2. สถาปัตยกรรม</h2>')
h.append(SVG)
h.append('<div class="cap">รูปที่ 1 การไหลของข้อมูล: กล่องเหลือง = node ที่พัฒนาในงานนี้ (และ YOLO detector), กล่องเขียว = ผลที่ส่งเข้า Nav2</div>')
h.append('<p>กล้องกับ LiDAR อยู่บนหุ่น ส่วน YOLO และ fusion รันบนคอมพิวเตอร์ fusion ทำงานทุกครั้งที่ได้ scan ใหม่ (5 Hz) '
         'โดยใช้ผล YOLO ล่าสุดที่อายุไม่เกิน 0.7 s ตำแหน่งกล้องเทียบตัวหุ่นมาจาก TF <code>base_link → camera_link</code> = (0.04, 0, 0.11) m '
         'หันไปทางแกน +x</p>')

# 3 code walkthrough

NODES = [
 ('บนหุ่น (Raspberry Pi)', [
  ('camera_publisher', 'object_detection_tracking', 'อ่านภาพจากกล้องแล้วส่งเป็น topic พร้อม CameraInfo (fx คำนวณจาก hfov_deg = 62.2° ตามสเปก ยังไม่ได้ calibrate)', 'กล้อง', '/camera/image_raw, /camera/camera_info'),
  ('hlds_laser_publisher', 'hls_lfcd_lds_driver', 'driver ของ LiDAR LDS อ่านระยะ 360 ลำต่อรอบ', 'LiDAR', '/scan (5 Hz)'),
  ('turtlebot3_node', 'turtlebot3_node', 'สั่งมอเตอร์ตามความเร็ว และส่ง odometry ล้อ, IMU, สถานะแบตเตอรี่', '/cmd_vel', '/odom, /imu, /joint_states, /battery_state'),
  ('robot_state_publisher + static TF', 'turtlebot3_bringup', 'ส่ง TF ตำแหน่งเซนเซอร์บนตัวหุ่น รวม base_link → camera_link (0.04, 0, 0.11)', 'URDF', '/tf_static'),
 ]),
 ('Perception (พัฒนาในงานนี้, รันบนคอมพิวเตอร์)', [
  ('object_detector', 'object_detection_tracking', 'รัน YOLOv5s (ONNX, OpenCV DNN) บนภาพ ได้ box + คลาส + คะแนน ของ 80 คลาส COCO ที่ ~7 Hz', '/camera/image_raw', '/detections, /detections/image'),
  ('obstacle_identifier', 'turtlebot3_reactive_nav', '<b>หัวใจของ fusion</b>: แบ่ง /scan เป็น cluster, ฉายลงภาพ, จับคู่กับ box, จำป้าย (person ติดแน่น), บอกสิ่งกีดขวางข้างหน้า, ลดความเร็วใกล้คน, สร้าง scan ที่ลบคนออก', '/scan, /scan_filtered, /detections, /camera/camera_info, TF', '/obstacle_ahead, /obstacles/labeled, /obstacles/markers, /speed_limit, /scan_semantic, /scan_filtered_semantic'),
  ('semantic_map', 'turtlebot3_reactive_nav', 'จำวัตถุที่มีป้ายเป็นตำแหน่งใน map frame (ยืนยันเมื่อเห็น 3 ครั้ง, ลบเมื่อ LiDAR มองทะลุ) และสร้าง keep-out mask', '/obstacles/labeled, /scan, /map, TF', '/semantic_map/objects, /semantic_map/markers, /semantic_map/mask, /semantic_map/filter_info'),
  ('fusion_visualizer', 'object_detection_tracking', 'วาดมุมกล้องและ wedge ของ detection แต่ละอันใน RViz ไว้ตรวจการ calibrate', '/detections, /camera/camera_info', '/fusion_viz/markers'),
 ]),
 ('ส่วนเสริมการนำทาง (งานก่อนหน้า)', [
  ('scan_filter', 'turtlebot3_reactive_nav', 'กรอง noise ของ LiDAR (speckle, ระยะต่ำสุด) ก่อนเข้า costmap', '/scan', '/scan_filtered'),
  ('ekf_node', 'turtlebot3_reactive_nav', 'EKF รวม odometry ล้อกับ gyro ของ IMU ได้ความเร็วและตำแหน่งที่นิ่งขึ้น', '/odom, /imu', '/odometry/filtered, TF odom → base_footprint (ใน sim)'),
  ('scan_map_corrector', 'turtlebot3_reactive_nav', 'เทียบ scan กับแผนที่ ถ้าตำแหน่งข้างเคียงเข้ากันได้ดีกว่าชัดเจนให้ส่งไปแก้ AMCL', '/scan, /map, TF', '/initialpose'),
  ('velocity_pid', 'turtlebot3_reactive_nav', 'PID ความเร็วแบบ closed-loop ระหว่างคำสั่งของ Nav2 กับหุ่น', '/cmd_vel_ref, /odometry/filtered', '/cmd_vel'),
 ]),
 ('Nav2', [
  ('map_server, amcl', 'nav2_bringup', 'โหลดแผนที่ และหาตำแหน่งหุ่นบนแผนที่ด้วย particle filter', '/scan, TF', '/map, TF map → odom, /amcl_pose'),
  ('global_costmap, local_costmap', 'nav2_costmap_2d', 'แผนที่ cost: static map + obstacle layer (อ่าน /scan_filtered_semantic เมื่อเปิด fusion) + inflation + <b>KeepoutFilter</b> (semantic mask)', '/map, /scan_filtered_semantic, /semantic_map/mask', 'costmap'),
  ('planner_server', 'nav2_planner', 'วางเส้นทางทั้งเส้นบน global costmap (GVD planner)', 'global costmap, goal', '/plan'),
  ('controller_server', 'nav2_controller', 'MPPI / DWB ตามเส้นทางและหลบสิ่งกีดขวางบน local costmap รับ speed limit จาก fusion', '/plan, local costmap, <b>/speed_limit</b>', '/cmd_vel_nav'),
  ('bt_navigator, behavior_server, smoother_server', 'nav2', 'behavior tree ที่ควบคุมทั้งการนำทาง และ recovery (หมุน, ถอย, รอ)', 'goal', 'action'),
  ('velocity_smoother', 'nav2_velocity_smoother', 'จำกัดความเร็ว/ความเร่งให้นุ่มนวล', '/cmd_vel_nav', '/cmd_vel_smoothed'),
  ('collision_monitor', 'nav2_collision_monitor', 'ด่านความปลอดภัยสุดท้าย: หยุด/ชะลอเมื่อมีจุดในพื้นที่รอบตัว (อ่าน /scan_semantic เมื่อเปิด fusion)', '/cmd_vel_smoothed, <b>/scan_semantic</b>', '/cmd_vel_ref'),
 ]),
]
h.append('<h3>2.1 หน้าที่ของแต่ละโหนด</h3>')
h.append('<table class="nodes"><tr><th style="width:17%">โหนด</th><th style="width:37%">หน้าที่</th><th style="width:22%">รับ</th><th style="width:24%">ส่ง</th></tr>')
for group, items in NODES:
    h.append(f'<tr><th colspan="4">{group}</th></tr>')
    for name, pkg, role, sub, pub in items:
        h.append(f'<tr><td><code>{name}</code><br><span class="small">{pkg}</span></td><td>{role}</td><td class="small">{sub}</td><td class="small">{pub}</td></tr>')
h.append('</table>')
h.append('<p class="small">ลำดับคำสั่งความเร็ว: controller_server → velocity_smoother → collision_monitor → velocity_pid → turtlebot3_node · '
         'เมื่อ <code>perception:=false</code> โหนดกลุ่ม Perception ไม่ถูกเปิด และ costmap กับ collision_monitor กลับไปอ่าน /scan_filtered และ /scan ตามเดิม</p>')
h.append('<div class="wide"><h3>2.2 ไดอะแกรมการเชื่อมต่อของโหนด</h3>'
         '<img src="nodes_diagram.svg" style="width:90%">'
         '<div class="cap">รูปที่ 2 โหนดทั้งหมดแบ่งเป็น 4 กลุ่มตามตารางในหัวข้อ 2.1 · เส้นแดง = 3 ช่องทางที่ fusion ส่งผลเข้า Nav2 '
         '(scan ที่ลบคนออก → costmap และ collision_monitor, /speed_limit → controller_server, /semantic_map/mask → KeepoutFilter) · '
         'เส้นน้ำเงิน = ลำดับคำสั่งความเร็วจาก controller_server ถึงมอเตอร์ · เมื่อ perception:=false กลุ่มที่ 2 ถูกปิด '
         'และเส้นแดงทั้งหมดหายไป costmap กับ collision_monitor กลับไปอ่าน /scan_filtered และ /scan ตามเดิม</div></div>')
h.append('<h2>3. การทำงานของโค้ด</h2>')
h.append('<h3>3.1 แบ่งจุด LiDAR เป็นวัตถุ (clustering)</h3>'
         '<p>แปลงแต่ละลำแสงเป็นจุด (x, y) แล้วไล่ตามลำดับมุม ถ้าจุดติดกันห่างเกิน 0.15 m หรือข้ามลำแสงเกิน 3 ลำ ให้เริ่มวัตถุใหม่ '
         'และรวม cluster แรกกับสุดท้ายถ้าต่อกันข้ามมุม ±180°</p>')
h.append('<pre>jumps = np.hypot(*np.diff(points, axis=0).T) &gt; gap      # gap = 0.15 m\njumps |= np.diff(beam_idx) &gt; max_beam_skip</pre>')
h.append('<h3>3.2 ฉายวัตถุลงภาพ (pinhole model)</h3>'
         '<p>แปลงจุดของ cluster เข้า frame กล้อง (x ไปข้างหน้า, y ไปทางซ้าย) แล้วหาคอลัมน์ภาพ u ด้วยค่า fx, cx จาก CameraInfo '
         '(fx = 265.2 px, cx = 160 สำหรับภาพ 320 px ซึ่งคำนวณจาก FOV 62.2° ตามสเปกของ Pi Camera v2 ยังไม่ได้ calibrate กล้องจริง) ได้ช่วงคอลัมน์ [u<sub>min</sub>, u<sub>max</sub>] ที่วัตถุครอบในภาพ '
         'ใช้เฉพาะแกนแนวนอน เพราะ LiDAR 2 มิติไม่มีข้อมูลความสูง</p>')
h.append('<pre>u = c<sub>x</sub> − f<sub>x</sub> · y<sub>cam</sub> / x<sub>cam</sub>          # obstacle_fusion.py: u[ok] = cx - fx * y[ok] / x[ok]</pre>')
h.append('<h3>3.3 จับคู่ box ของ YOLO กับวัตถุ LiDAR</h3>'
         '<p>สำหรับแต่ละ box คำนวณ coverage = สัดส่วนของช่วง [u<sub>min</sub>, u<sub>max</sub>] ของ cluster ที่อยู่ใน box '
         'cluster ที่ coverage ≥ 0.5 เป็นผู้สมัคร แล้วให้ป้ายกับ<b>ตัวที่ใกล้ที่สุด</b> (สิ่งที่อยู่หน้าบังสิ่งที่อยู่หลังใน box เดียวกัน) '
         'รวมถึงผู้สมัครที่อยู่ลึกกว่าไม่เกิน 0.4 m (ขาคนสองข้างมักเป็นสอง cluster) cluster ที่ไม่มี box ได้ป้าย <code>wall</code> ถ้ายาว ≥ 0.8 m นอกนั้น <code>unknown</code></p>')
h.append('<pre>nearest = min(c.distance for c in candidates)\nfor c in candidates:\n    if c.distance - nearest &lt;= same_object_depth:          # 0.4 m\n        c.label, c.score, c.source = det.label, det.score, \'camera\'</pre>')
h.append('<h3>3.4 ความจำป้าย (LabelMemory)</h3>'
         '<p>YOLO หลุดบางเฟรม และพอเข้าใกล้คน กล้องที่สูง 11 cm เห็นแค่ขาจนจำไม่ได้ จึงติดตาม cluster ข้ามเวลาใน frame <code>odom</code> '
         '(จับคู่ด้วยระยะ centroid ≤ 0.35 m) ป้ายทั่วไปอยู่ได้ 1.5 s หลังกล้องเห็นครั้งสุดท้าย ส่วน <code>person</code> เป็น<b>ป้ายติดแน่น</b> '
         'อยู่ตราบที่ LiDAR ยังตามเห็น (สูงสุด 60 s) และ cluster ใหม่ขนาดเล็กที่โผล่ใกล้ track คน (ขาที่แยกออก) ได้ป้ายต่อ '
         'กันพลาดด้วยการจำกัดขนาด cluster (รับป้ายต่อได้ ≤ 0.3 m, ใช้ป้ายจากความจำได้ ≤ 0.6 m) ผนังจึงไม่กลายเป็นคน</p>')
h.append('<pre>def _hold(self, label):\n    return self.sticky_max_time if label in self.sticky else self.hold_time   # 60 s : 1.5 s</pre>')

h.append('<h3>3.5 นำผลไปใช้ในการนำทาง (3 ช่องทาง)</h3>')
h.append('<table><tr><th>ช่องทาง</th><th>ทำอะไร</th><th>ส่วนของ Nav2 ที่รับ</th></tr>'
         '<tr><td><b>1. scan แบบ semantic</b><br>(<code>pass_through_classes</code> = person)</td>'
         '<td>สร้างสำเนา scan ที่<b>ลบลำแสงที่ชนคน</b> แทนด้วยระยะของพื้นหลังจากลำแสงข้างเคียง (เช่นผนังด้านหลัง) '
         'ถ้าไม่มีพื้นหลังให้ใช้ 2.9 m ซึ่งอยู่ระหว่าง obstacle_max_range (2.5) กับ raytrace_max_range (3.0) จึงล้าง costmap โดยไม่ mark อะไร '
         'ลบเฉพาะ cluster ที่กล้องติดป้าย และกว้างไม่เกิน 0.5 m</td>'
         '<td>obstacle layer ของ global/local costmap อ่าน <code>/scan_filtered_semantic</code>, collision_monitor อ่าน <code>/scan_semantic</code></td></tr>'
         '<tr><td><b>2. จำกัดความเร็ว</b></td><td>คน/สัตว์อยู่ในเส้นทางภายใน 1.5 m → ส่ง <code>nav2_msgs/SpeedLimit</code> 40% (ชนเบา ๆ ที่ ~0.09 m/s)</td>'
         '<td>controller_server</td></tr>'
         '<tr><td><b>3. keep-out mask</b></td><td>วัตถุที่ยืนยันแล้ว (เห็น 3 ครั้ง) และไม่ใช่คลาสที่วิ่งผ่าน กลายเป็นวงห้ามเข้า: '
         'รัศมี = ขนาดวัตถุ/2 + padding ตามคลาส + รัศมีหุ่น แล้วไล่ cost ลดลงอีก 0.3 m</td>'
         '<td>KeepoutFilter ใน costmap ทั้งสอง (<code>/semantic_map/mask</code>)</td></tr></table>')
h.append('<pre>fill = max(neigh) if neigh else clear_range        # remove_beams(): พื้นหลังแทนคน\nmsg.speed_limit = slow_percent if slow else 0.0      # 0 = ไม่จำกัด</pre>')
h.append('<p class="small">รายละเอียดที่ต้องระวัง: (1) KeepoutFilter ของ Nav2 Jazzy อัปเดต cell (0,0)…(กว้าง, สูง) นับจากจุดกำเนิดของ costmap '
         'เมื่อได้ mask ใหม่ mask จึงต้องมีจุดกำเนิดและขนาดเท่า /map (2) KeepoutFilter เพิ่ม cost ได้อย่างเดียว ลดไม่ได้ '
         'การ "ไม่หลบคน" จึงต้องทำที่ระดับ scan แทน (3) ถ้า node fusion หยุด scan แบบ semantic จะหยุดตาม แล้ว Nav2 และ collision_monitor '
         'จะหยุดหุ่น (fail-safe) (4) เปิดด้วย <code>reactive_navigation.launch.py perception:=true</code>, ถ้า <code>perception:=false</code> '
         'Nav2 ทำงานด้วย LiDAR อย่างเดียวเหมือนเดิมทุกประการ</p>')

# 4 experiments
h.append('<h2>4. การทดลองบนหุ่นจริง</h2>')
h.append('<p>สนามรูปตัว L (แผนที่ l_wall_real) สั่งเป้าหมายห่างราว 2.5 m โดยมีคนยืนหรือเดินอยู่ในทางเดิน บันทึก rosbag 3 รอบ '
         '(camera_1, camera_2, camera_3) controller = MPPI, <code>pass_through_classes = person</code></p>')
h.append('<table><tr><th></th><th>camera_1</th><th>camera_2</th><th>camera_3</th></tr>'
         '<tr><td>ผลการนำทาง</td><td class="n">✅ ถึงเป้า</td><td class="n">✅ ถึงเป้า</td><td class="n">✅ ถึงเป้า</td></tr>'
         '<tr><td>เวลาถึงเป้า / ระยะทาง</td><td class="n">73.8 s / 2.59 m</td><td class="n">89.3 s / 3.06 m</td><td class="n">88.7 s / 2.87 m</td></tr>'
         '<tr><td>เวลาที่วิ่งเข้าหาคน (คนถูกลบจาก scan ของ Nav2)</td><td class="n">24.6 s</td><td class="n">28.4 s</td><td class="n">14.8 s</td></tr>'
         '<tr><td>ระยะใกล้คนที่สุด</td><td class="n">0.09 m</td><td class="n">0.09 m</td><td class="n">0.10 m</td></tr>'
         '<tr><td>เฟรมที่ YOLO เจออะไรบ้าง (YOLO ~7 Hz)</td><td class="n">11%</td><td class="n">28%</td><td class="n">16%</td></tr>'
         '<tr><td>ป้ายผิด (toilet / refrigerator / sink)</td><td class="n">74 ครั้ง</td><td class="n">155 ครั้ง</td><td class="n">131 ครั้ง</td></tr>'
         '<tr><td>collision_monitor หยุดหุ่น: PolygonStop / invalid source</td><td class="n">1 / 0</td><td class="n">3 / 1</td><td class="n">2 / 4</td></tr></table>')
h.append('<img src="traj1.png" style="width:86%">')
h.append('<div class="cap">รูปที่ 3 camera_1: เส้นแดง = ช่วงที่วิ่งเข้าหาคน, จุดเขียว = ตำแหน่งที่ระบบเห็นคน, จุดม่วง/น้ำตาล = YOLO ทายผิด, สี่เหลี่ยม = วัตถุใน semantic map, X = collision_monitor หยุด</div>')
h.append('<img src="time3.png" style="width:86%">')
h.append('<div class="cap">รูปที่ 4 camera_3: ระยะสิ่งกีดขวางข้างหน้าตามเวลา ช่วงแถบแดงคือช่วงที่คนถูกลบจาก scan ของ Nav2 '
         'ช่วง 82–87 s ป้าย person (จากความจำ) อยู่ได้จนเหลือ 0.10 m แล้วถูก refrigerator ทับ → PolygonStop</div>')

# 5 comparison
h.append('<div class="page"></div><h2>5. เปรียบเทียบ: LiDAR อย่างเดียว กับ Camera–LiDAR fusion</h2>')
h.append('<table><tr><th style="width:18%">หัวข้อ</th><th style="width:41%">LiDAR อย่างเดียว</th><th style="width:41%">Camera–LiDAR fusion</th></tr>'
         '<tr><td>รู้ว่าสิ่งกีดขวางคืออะไร</td><td><span class="con">ไม่รู้</span> คนกับผนังเป็นจุดเหมือนกัน หลบทุกอย่างแบบเดียวกัน</td>'
         '<td><span class="pro">รู้</span> 80 คลาสของ COCO จึงทำพฤติกรรมต่างกันตามคลาสได้ (วิ่งเข้าหาคน, ลดความเร็ว, เว้นระยะเพิ่ม) '
         'ในการทดลองแยกคนได้และวิ่งเข้าไปถึง 0.09 m</td></tr>'
         '<tr><td>ระยะและตำแหน่ง</td><td><span class="pro">แม่น</span> วัดระยะตรง ±1–2 cm รอบตัว 360°</td>'
         '<td>ระยะยังมาจาก LiDAR จึงแม่นเท่ากัน แต่<span class="con">ป้ายใช้ได้เฉพาะในมุมกล้อง 62°</span> ด้านข้างและด้านหลังยังเป็น LiDAR ล้วน</td></tr>'
         '<tr><td>ความน่าเชื่อถือของการรับรู้</td><td><span class="pro">สูง</span> ไม่ขึ้นกับแสง สี ลวดลาย</td>'
         '<td><span class="con">ขึ้นกับ YOLO</span>: เจอวัตถุแค่ 11–28% ของเฟรม, ทายผิด 74–155 ครั้งต่อรอบ (ผนังขาว = toilet/refrigerator), '
         'ใกล้มากเห็นแค่ขาแล้วป้ายสลับ ทำให้เกิด PolygonStop 1–3 ครั้งต่อรอบ</td></tr>'
         '<tr><td>ความหน่วง</td><td><span class="pro">ต่ำ</span> scan 5 Hz เข้า costmap โดยตรง</td>'
         '<td>YOLO หน่วง 0.13–0.17 s (median) และวัตถุต้องเห็น 3 ครั้งก่อนเข้า semantic map ก่อนกล้องจำได้ Nav2 ยังมองคนเป็นสิ่งกีดขวางปกติ</td></tr>'
         '<tr><td>ทรัพยากร</td><td><span class="pro">เบา</span> รันบน Raspberry Pi ของหุ่นได้</td>'
         '<td><span class="con">หนัก</span> YOLO ต้องรันบนคอมพิวเตอร์ และส่งภาพผ่าน Wi-Fi (~10 fps)</td></tr>'
         '<tr><td>การติดตั้ง</td><td>ต้องการแค่ TF ของ LiDAR</td><td><span class="con">ต้อง calibrate</span> ตำแหน่ง/มุมกล้อง (TF) และ FOV ถ้าผิด box จะชี้ผิด cluster</td></tr>'
         '<tr><td>ความปลอดภัย</td><td><span class="pro">อนุรักษ์นิยม</span> หลบทุกอย่างที่เห็น</td>'
         '<td>มีโหมดใหม่ที่<span class="con">เสี่ยงขึ้น</span>: ถ้ากล้องทายผิดว่าเป็นคลาสที่วิ่งผ่าน หุ่นจะไม่หลบ จึงต้องมีด่านกันพลาด '
         '(เฉพาะ cluster ≤ 0.5 m, ต้องมีป้ายจากกล้อง, ลดความเร็ว, fail-safe เมื่อ node หยุด) '
         'ในข้อมูลพบป้าย person ลามไปติดผนังข้างคน 19–27% ของจุด person</td></tr>'
         '<tr><td>ความจำระยะยาว</td><td>costmap ลบสิ่งกีดขวางเมื่อมองไม่เห็นแล้ว ไม่รู้ว่าเคยเป็นอะไร</td>'
         '<td><span class="pro">semantic map</span> จำว่าวัตถุอะไรอยู่ตรงไหน (บันทึกลงไฟล์ได้) แต่ถ้าทายผิดจะได้ keep-out zone ปลอม '
         '(camera_3: toilet ห่างเป้าหมาย 0.14 m)</td></tr>'
         '<tr><td>ข้อจำกัดร่วม</td><td colspan="2">LiDAR 2 มิติเห็นเฉพาะที่ระดับ ~17 cm ทั้งสองแบบ ของเตี้ยกว่านี้ (เช่นขวดเล็ก) '
         'ไม่ถูกตรวจจับ fusion ไม่ช่วยเรื่องนี้ เพราะป้ายต้องผูกกับ cluster ของ LiDAR</td></tr></table>')
h.append('<h3>เชิงตัวเลข</h3>'
         '<p>ระบบ LiDAR อย่างเดียวในงานก่อนหน้า (Gazebo ทางเดิน 9 m, MPPI และ DWB) ถึงเป้าทุกรอบ หลบสิ่งกีดขวางที่วิ่งตัดหน้าโดยเหลือระยะห่าง '
         '0.26–0.43 m ซึ่งเป็นพฤติกรรมที่ต้องการเมื่อเป้าหมายคือ "ไม่ชน" แต่ทำพฤติกรรม "เข้าหาคน" ไม่ได้เลย '
         'ส่วน fusion ทำได้ (เข้าใกล้ 0.09–0.10 m) โดยแลกกับการหยุดกลางทางจากป้ายสลับ 1–3 ครั้งต่อรอบ</p>'
         '<p class="small">หมายเหตุ: ผล LiDAR อย่างเดียวมาจากสนามและสถานการณ์ต่างกัน (Gazebo, สิ่งกีดขวางทรงกระบอก) จึงเทียบได้เชิงพฤติกรรม '
         'ไม่ใช่เวลาต่อเวลา การเทียบตรง ๆ ควรวิ่งสนาม L เดิมด้วย <code>perception:=false</code> อีก 3 รอบ</p>')
h.append('<div class="two"><div class="box ok"><b>เลือก LiDAR อย่างเดียว</b> เมื่อต้องการแค่ไม่ชน ต้องการความเสถียรสูง ทรัพยากรจำกัด '
         'หรือแสงไม่ดี</div><div class="box"><b>เลือก fusion</b> เมื่อพฤติกรรมต้องขึ้นกับประเภทวัตถุ เช่น ลดความเร็วใกล้คน, เข้าหาคน, '
         'หลบของบางอย่างไกลกว่าปกติ หรือต้องการแผนที่ที่บอกว่าอะไรอยู่ตรงไหน</div></div>')

# 6 conclusion
h.append('<h2>6. สรุปและงานต่อไป</h2>'
         '<p>package ที่พัฒนาใช้ LiDAR บอกตำแหน่งและกล้องบอกชนิด แล้วส่งผลเข้า Nav2 ผ่านช่องทางมาตรฐาน (scan, speed limit, costmap filter) '
         'โดยไม่ต้องแก้ controller หรือ planner และปิดได้ด้วย parameter เดียว ผลบนหุ่นจริงยืนยันว่าหุ่นทำพฤติกรรมตามประเภทวัตถุได้ '
         'จุดอ่อนหลักมาจากความแม่นของ YOLO ไม่ใช่จาก fusion</p><ol>'
         '<li>ป้องกันป้าย person ถูกทับด้วยคลาสอื่นไม่กี่เฟรม (โหวตสะสม) แก้ PolygonStop ตอนเข้าใกล้</li>'
         '<li>ให้ semantic map รับเฉพาะคลาสที่กำหนดหรือคะแนน ≥ 0.6 ตัด keep-out zone ปลอม</li>'
         '<li>ลด <code>same_object_depth</code> เหลือ ~0.25 m ไม่ให้ป้ายคนลามไปผนัง</li>'
         '<li>hysteresis ของ speed limit (คงไว้ 1.5 s) และ sync นาฬิกาหุ่น–คอมพิวเตอร์ด้วย chrony</li></ol>')
h.append('<h3>วิธีใช้งาน</h3><pre>colcon build --symlink-install &amp;&amp; source install/setup.bash\n'
         'ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py perception:=true      # fusion\n'
         'ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py perception:=false     # LiDAR อย่างเดียว\n'
         'ros2 launch turtlebot3_reactive_sim sim.launch.py perception:=true obstacle_shape:=person   # Gazebo\n'
         'ros2 topic echo /obstacle_ahead --field data</pre>')
h.append('</body></html>')
(HERE / 'report.html').write_text('\n'.join(h), encoding='utf-8')
print('ok')
