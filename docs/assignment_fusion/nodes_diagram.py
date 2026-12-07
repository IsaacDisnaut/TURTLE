"""Hand-laid-out node diagram (4 columns = the 4 groups of the node table) -> nodes_diagram.svg."""
from pathlib import Path

W, H = 1000, 640
C = {  # (fill, stroke)
    'robot': ('#ddf4ff', '#0969da'), 'perc': ('#fff8c5', '#9a6700'),
    'help': ('#ffffff', '#8c959f'), 'nav': ('#dafbe1', '#1a7f37'), 'misc': ('#f6f8fa', '#8c959f')}
PANEL = {'robot': '#f0f7ff', 'perc': '#fffbea', 'help': '#f6f8fa', 'nav': '#effaf1'}
RED, GOLD, BLUE, GREY = '#d1242f', '#9a6700', '#0969da', '#6e7781'

out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="100%" '
       'font-family="Noto Sans Thai, Noto Sans, sans-serif">',
       '<defs>' + ''.join(
           f'<marker id="m{n}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6.5" '
           f'markerHeight="6.5" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="{c}"/></marker>'
           for n, c in (('r', RED), ('g', GOLD), ('b', BLUE), ('k', GREY))) + '</defs>',
       '<style>.t{font-size:12px;font-weight:700;fill:#1f2328}.s{font-size:9.6px;fill:#57606a}'
       '.e{font-family:Noto Sans Mono,monospace;font-size:8.6px}.p{font-size:13px;font-weight:700}</style>']


def panel(key, x, y, w, h, title):
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="9" fill="{PANEL[key]}" '
               f'stroke="{C[key][1]}" stroke-width="1.2"/>')
    out.append(f'<text x="{x + w / 2}" y="{y + 18}" text-anchor="middle" class="p" fill="{C[key][1]}">{title}</text>')


def box(key, x, y, w, h, title, *subs, dashed=False, bold=False):
    f, s = C[key]
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="7" fill="{f}" stroke="{s}" '
               f'stroke-width="{2.4 if bold else 1.2}"' + (' stroke-dasharray="5 3"' if dashed else '') + '/>')
    ty = y + h / 2 - 6 * len(subs) + 4
    out.append(f'<text x="{x + w / 2}" y="{ty}" text-anchor="middle" class="t">{title}</text>')
    for k, sub in enumerate(subs):
        out.append(f'<text x="{x + w / 2}" y="{ty + 13 + 11.5 * k}" text-anchor="middle" class="s">{sub}</text>')


def edge(pts, color=GREY, label=None, lx=None, ly=None, width=1.2, dash=None, anchor='middle'):
    m = {RED: 'r', GOLD: 'g', BLUE: 'b'}.get(color, 'k')
    d = 'M' + ' L'.join(f'{x},{y}' for x, y in pts)
    out.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}" '
               f'stroke-linejoin="round"' + (f' stroke-dasharray="{dash}"' if dash else '') +
               f' marker-end="url(#m{m})"/>')
    if label:
        for k, line in enumerate(label.split('\n')):
            out.append(f'<text x="{lx}" y="{ly + 10 * k}" text-anchor="{anchor}" class="e" '
                       f'fill="{color if color != GREY else "#57606a"}">{line}</text>')


# panels (4 groups of the node table)
panel('robot', 10, 30, 190, 565, '1. บนหุ่น (Raspberry Pi)')
panel('perc', 225, 30, 250, 410, '2. Perception (งานนี้)')
panel('help', 500, 30, 215, 565, '3. ส่วนเสริมการนำทาง')
panel('nav', 740, 30, 250, 565, '4. Nav2')

# boxes
box('robot', 25, 62, 160, 46, 'camera_publisher', 'กล้อง → ภาพ + CameraInfo')
box('robot', 25, 168, 160, 46, 'hlds_laser_publisher', 'LiDAR 360°, 5 Hz')
box('robot', 25, 280, 160, 46, 'robot_state_publisher', 'TF ตำแหน่งเซนเซอร์')
box('robot', 25, 515, 160, 46, 'turtlebot3_node', 'มอเตอร์, odometry, IMU')
box('perc', 250, 62, 200, 46, 'object_detector', 'YOLOv5s → box + คลาส (~7 Hz)')
box('perc', 240, 160, 220, 84, 'obstacle_identifier', 'หัวใจของ fusion: cluster LiDAR', 'ฉายลงภาพ, จับคู่กับ box YOLO', 'จำป้าย (person ติดแน่น)', bold=True)
box('perc', 250, 298, 200, 50, 'semantic_map', 'จำวัตถุในแผนที่ + keep-out mask')
box('perc', 250, 382, 200, 42, 'fusion_visualizer', 'มุมกล้อง + box ใน RViz', dashed=True)
box('misc', 270, 470, 160, 42, 'RViz', 'ป้าย, markers, mask')
box('help', 515, 168, 185, 46, 'scan_filter', 'กรอง noise LiDAR')
box('help', 515, 248, 185, 46, 'scan_map_corrector', 'แก้ตำแหน่ง AMCL')
box('help', 515, 428, 185, 46, 'ekf_node', 'odom ล้อ + gyro')
box('help', 515, 515, 185, 46, 'velocity_pid', 'ความเร็วแบบป้อนกลับ')
box('nav', 755, 58, 220, 46, 'map_server + amcl', 'แผนที่ + หาตำแหน่งหุ่น')
box('nav', 755, 138, 220, 56, 'global / local costmap', 'obstacle layer + inflation', '+ KeepoutFilter')
box('nav', 755, 230, 105, 46, 'planner_server', 'GVD')
box('nav', 870, 230, 105, 46, 'bt_navigator', 'behavior, smoother')
box('nav', 755, 318, 220, 46, 'controller_server', 'MPPI')
box('nav', 755, 408, 220, 40, 'velocity_smoother')
box('nav', 755, 498, 220, 50, 'collision_monitor', 'ด่านความปลอดภัยสุดท้าย')

# sensors -> perception
edge([(185, 85), (248, 85)], label='/camera/\nimage_raw', lx=216, ly=70)
edge([(185, 97), (214, 97), (214, 180), (238, 180)], dash='4 3', label='camera_info', lx=211, ly=140, anchor='end')
edge([(185, 191), (238, 203)], GOLD, '/scan', 212, 190, width=1.8)
edge([(350, 108), (350, 158)], GOLD, '/detections', 354, 137, width=1.8, anchor='start')
edge([(185, 303), (220, 303), (220, 230), (238, 230)], dash='2 3', label='TF', lx=216, ly=268, anchor='end')
edge([(450, 92), (466, 92), (466, 403), (452, 403)], dash='4 3')
# LiDAR trunk -> scan_filter and -> amcl
edge([(105, 168), (105, 148), (507, 148), (507, 186), (513, 186)], label='/scan', lx=140, ly=162)
edge([(507, 148), (725, 148), (725, 84), (753, 84)], label='/scan', lx=711, ly=110, anchor='end')
edge([(515, 202), (462, 214)], label='/scan_filtered', lx=607, ly=228)
edge([(350, 244), (350, 296)], GOLD, '/obstacles/labeled', 354, 274, width=1.8, anchor='start')
# perception -> RViz
edge([(350, 424), (350, 468)], dash='4 3', label='markers', lx=354, ly=450, anchor='start')
edge([(240, 214), (232, 214), (232, 490), (268, 490)], dash='4 3', label='/obstacle_ahead', lx=236, ly=455, anchor='start')

# FUSION -> NAV2 (red)
edge([(460, 178), (484, 178), (484, 124), (733, 124), (733, 160), (753, 160)], RED,
     '/scan_filtered_semantic (ลบคนออก)', 610, 119, width=2.6)
edge([(450, 318), (745, 318), (745, 186), (753, 186)], RED, '/semantic_map/mask', 600, 313, width=2.6)
edge([(460, 222), (490, 222), (490, 341), (753, 341)], RED, '/speed_limit (40%)', 625, 336, width=2.6)
edge([(460, 236), (478, 236), (478, 497), (733, 497), (733, 516), (753, 516)], RED,
     '/scan_semantic (ลบคนออก)', 610, 492, width=2.6)

# helpers / localisation
edge([(700, 264), (715, 264), (715, 70), (753, 70)], dash='4 3', label='/initialpose', lx=711, ly=230, anchor='end')
edge([(185, 530), (495, 530), (495, 452), (513, 452)], label='/odom, /imu', lx=330, ly=526)
edge([(607, 474), (607, 513)], dash='4 3', label='/odometry/filtered', lx=603, ly=510, anchor='end')

# Nav2 internal
edge([(865, 104), (865, 136)], label='/map', lx=869, ly=124, anchor='start')
edge([(807, 194), (807, 228)], label='global', lx=811, ly=214, anchor='start')
edge([(970, 194), (983, 194), (983, 330), (977, 330)], label='local', lx=979, ly=212, anchor='end')
edge([(807, 276), (807, 316)], label='/plan', lx=811, ly=300, anchor='start')
edge([(870, 253), (862, 253)], dash='3 3')
edge([(922, 276), (922, 316)], dash='3 3', label='action', lx=926, ly=300, anchor='start')

# velocity command chain (blue)
edge([(865, 364), (865, 406)], BLUE, '/cmd_vel_nav', 869, 389, width=2, anchor='start')
edge([(865, 448), (865, 496)], BLUE, '/cmd_vel_smoothed', 869, 476, width=2, anchor='start')
edge([(755, 538), (702, 538)], BLUE, '/cmd_vel\n_ref', 728, 554, width=2)
edge([(607, 561), (607, 578), (105, 578), (105, 563)], BLUE, '/cmd_vel → มอเตอร์', 356, 574, width=2)

# legend
lx = 20
for color, text, dash in ((RED, 'จุดที่ fusion ส่งผลเข้า Nav2', None), (GOLD, 'ข้อมูลหลักของ fusion', None),
                          (BLUE, 'คำสั่งความเร็วไปมอเตอร์', None), (GREY, 'ข้อมูลอื่น', None),
                          (GREY, 'ข้อมูลเสริม / แสดงผล', '4 3')):
    out.append(f'<line x1="{lx}" y1="618" x2="{lx + 30}" y2="618" stroke="{color}" stroke-width="{2.6 if color == RED else 2}"'
               + (f' stroke-dasharray="{dash}"' if dash else '') + '/>')
    out.append(f'<text x="{lx + 36}" y="622" class="s" style="font-size:10.5px">{text}</text>')
    lx += 195
out.append('</svg>')
Path(__file__).with_name('nodes_diagram.svg').write_text('\n'.join(out), encoding='utf-8')
print('ok')
