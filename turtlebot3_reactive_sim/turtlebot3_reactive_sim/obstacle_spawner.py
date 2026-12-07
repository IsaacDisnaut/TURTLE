"""Spawn dynamic obstacles in Gazebo that move in a straight line, then despawn.

Each obstacle is a model with gz VelocityControl (`initial_linear`): it moves at
constant `speed` along its heading. After `distance / speed` seconds (sim time) it is
removed. No per-tick pose commands are needed.

Ways to spawn (positions in the `map` frame, which equals the Gazebo world frame):
  1. RViz "Publish Point" tool  -> /clicked_point (PointStamped)
       direction from `direction_mode`:
         cross        : move perpendicular to the robot's heading, across its path
                        (falls back to crossing y = 0 if the robot pose is unknown) [default]
         toward_robot : move toward the robot's current position
  2. /spawn_obstacle (PoseStamped): position + yaw = start point and heading
       ros2 topic pub --once /spawn_obstacle geometry_msgs/msg/PoseStamped \
         "{header: {frame_id: map}, pose: {position: {x: 3.0, y: 0.5}, orientation: {z: -0.7071, w: 0.7071}}}"
  3. auto_spawn_period > 0: every N seconds spawn one `auto_ahead` m in front of the
     robot, offset `auto_lateral` m to alternating sides, crossing its path.

Each obstacle's path is shown in RViz as an arrow on /obstacle_paths.
"""

import math
import signal

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped, PoseStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

SDF_TEMPLATE = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <link name="link">
      <gravity>false</gravity>
      <inertial>
        <mass>5.0</mass>
        <inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia>
      </inertial>
      <collision name="collision"><geometry>{geometry}</geometry></collision>
      <visual name="visual">
        <geometry>{geometry}</geometry>
        <material><ambient>0.9 0.2 0.1 1</ambient><diffuse>0.9 0.2 0.1 1</diffuse></material>
      </visual>
    </link>
    <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
      <initial_linear>{speed} 0 0</initial_linear>
    </plugin>
  </model>
</sdf>"""


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def cross_heading(y, centre_y=0.0):
    """Fallback: heading that crosses the line y = centre_y from the given side."""
    return -math.pi / 2 if y > centre_y else math.pi / 2


def cross_path_heading(px, py, rx, ry, ryaw):
    """Heading perpendicular to the robot's direction of travel, toward its path.

    The robot's path is approximated by the line through (rx, ry) along ryaw. A point on
    the robot's left moves to the right (ryaw - 90 deg) and vice versa, so the obstacle
    crosses in front of / beside the robot whatever the map shape.
    """
    side = math.cos(ryaw) * (py - ry) - math.sin(ryaw) * (px - rx)   # > 0: left of robot
    return ryaw - math.pi / 2 if side > 0 else ryaw + math.pi / 2


# Standing person mesh from Gazebo Fuel (CC-BY 4.0, OpenRobotics). Gazebo downloads it on
# first use and caches it in ~/.gz/fuel. Origin at the feet; YOLO sees a 'person', the
# LiDAR sees the legs. Collision is a simple cylinder.
PERSON_MESH = ('https://fuel.gazebosim.org/1.0/OpenRobotics/models/Standing person'
               '/tip/files/meshes/standing.dae')
PERSON_SDF_TEMPLATE = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <link name="link">
      <gravity>false</gravity>
      <inertial>
        <pose>0 0 0.9 0 0 0</pose>
        <mass>5.0</mass>
        <inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia>
      </inertial>
      <collision name="collision">
        <pose>0 0 0.9 0 0 0</pose>
        <geometry><cylinder><radius>0.2</radius><length>1.8</length></cylinder></geometry>
      </collision>
      <visual name="visual">
        <pose>0 0 0.02 0.04 0 0</pose>
        <geometry><mesh><uri>{mesh}</uri></mesh></geometry>
      </visual>
    </link>
    <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
      <initial_linear>{speed} 0 0</initial_linear>
    </plugin>
  </model>
</sdf>"""


def obstacle_sdf(name, shape, radius, size_x, size_y, height, speed):
    if shape == 'person':
        return PERSON_SDF_TEMPLATE.format(name=name, mesh=PERSON_MESH, speed=speed)
    if shape == 'box':
        geometry = f'<box><size>{size_x} {size_y} {height}</size></box>'
    else:
        geometry = f'<cylinder><radius>{radius}</radius><length>{height}</length></cylinder>'
    return SDF_TEMPLATE.format(name=name, geometry=geometry, speed=speed)


class ObstacleSpawner(Node):

    def __init__(self):
        super().__init__('obstacle_spawner')
        p = self.declare_parameter
        self.world = p('world', 'corridor').value
        self.map_frame = p('map_frame', 'map').value
        self.robot_frame = p('robot_frame', 'base_footprint').value
        self.speed = p('speed', 0.3).value
        self.distance = p('distance', 1.0).value
        self.shape = p('shape', 'cylinder').value          # cylinder | box | person
        self.radius = p('radius', 0.12).value
        self.size_x = p('size_x', 0.25).value
        self.size_y = p('size_y', 0.25).value
        self.height = p('height', 0.5).value
        self.direction_mode = p('direction_mode', 'cross').value
        self.corridor_centre_y = p('corridor_centre_y', 0.0).value
        self.max_active = p('max_active', 10).value
        self.auto_period = p('auto_spawn_period', 0.0).value
        self.auto_ahead = p('auto_ahead', 1.5).value
        self.auto_lateral = p('auto_lateral', 0.5).value

        self.spawn_cli = self.create_client(SpawnEntity, f'/world/{self.world}/create')
        self.remove_cli = self.create_client(DeleteEntity, f'/world/{self.world}/remove')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.active = {}        # name -> despawn time [s]
        self.counter = 0
        self.auto_side = 1.0

        self.marker_pub = self.create_publisher(MarkerArray, 'obstacle_paths', 10)
        self.create_subscription(PointStamped, 'clicked_point', self.clicked_cb, 10)
        self.create_subscription(PoseStamped, 'spawn_obstacle', self.pose_cb, 10)
        self.create_timer(0.05, self.despawn_tick)
        if self.auto_period > 0.0:
            self.create_timer(self.auto_period, self.auto_tick)

        self.get_logger().info(
            f'Obstacle spawner ready (world "{self.world}"): {self.shape}, {self.speed} m/s for '
            f'{self.distance} m. Click with RViz "Publish Point" or publish /spawn_obstacle.'
            + (f' Auto-spawn every {self.auto_period}s.' if self.auto_period > 0 else ''))

    # ---------------------------------------------------------------- helpers
    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def to_map(self, frame, x, y):
        """Transform a 2D point into the map frame. Returns (x, y, yaw_offset) or None."""
        if not frame or frame == self.map_frame:
            return x, y, 0.0
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, frame, rclpy.time.Time())
        except TransformException as e:
            self.get_logger().warn(f'Cannot transform {frame} -> {self.map_frame}: {e}')
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = yaw_from_quat(q)
        c, s = math.cos(yaw), math.sin(yaw)
        return t.x + c * x - s * y, t.y + s * x + c * y, yaw

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.robot_frame, rclpy.time.Time())
        except TransformException:
            return None
        return (tf.transform.translation.x, tf.transform.translation.y,
                yaw_from_quat(tf.transform.rotation))

    # -------------------------------------------------------------- callbacks
    def clicked_cb(self, msg):
        res = self.to_map(msg.header.frame_id, msg.point.x, msg.point.y)
        if res is None:
            return
        x, y, _ = res
        robot = self.robot_pose()
        if robot is None:
            self.get_logger().warn('Robot pose unknown (TF map->base), crossing y = '
                                   f'{self.corridor_centre_y} instead')
            heading = cross_heading(y, self.corridor_centre_y)
        elif self.direction_mode == 'toward_robot':
            heading = math.atan2(robot[1] - y, robot[0] - x)
        else:
            heading = cross_path_heading(x, y, *robot)
        self.spawn(x, y, heading)

    def pose_cb(self, msg):
        res = self.to_map(msg.header.frame_id, msg.pose.position.x, msg.pose.position.y)
        if res is None:
            return
        x, y, yaw_off = res
        self.spawn(x, y, yaw_from_quat(msg.pose.orientation) + yaw_off)

    def auto_tick(self):
        robot = self.robot_pose()
        if robot is None:
            self.get_logger().warn('Auto-spawn: robot pose unknown (TF map->base)',
                                   throttle_duration_sec=10.0)
            return
        rx, ry, ryaw = robot
        side = self.auto_side
        self.auto_side = -side
        # Point ahead of the robot, shifted sideways; obstacle moves across the robot's path.
        ax = rx + self.auto_ahead * math.cos(ryaw) - side * self.auto_lateral * math.sin(ryaw)
        ay = ry + self.auto_ahead * math.sin(ryaw) + side * self.auto_lateral * math.cos(ryaw)
        heading = ryaw - side * math.pi / 2
        self.spawn(ax, ay, heading)

    # ------------------------------------------------------------ spawn/remove
    def spawn(self, x, y, heading):
        if len(self.active) >= self.max_active:
            self.get_logger().warn(f'{len(self.active)} obstacles active, not spawning more')
            return
        if not self.spawn_cli.service_is_ready():
            self.get_logger().error(
                f'Service /world/{self.world}/create not available (is the gz bridge running?)')
            return

        self.counter += 1
        name = f'moving_obstacle_{self.counter}'
        req = SpawnEntity.Request()
        ef = req.entity_factory
        ef.name = name
        ef.allow_renaming = False
        ef.sdf = obstacle_sdf(name, self.shape, self.radius, self.size_x, self.size_y,
                              self.height, self.speed)
        ef.pose.position.x = float(x)
        ef.pose.position.y = float(y)
        # primitives: origin at the centre; person mesh: origin at the feet
        ef.pose.position.z = 0.01 if self.shape == 'person' else self.height / 2.0 + 0.01
        ef.pose.orientation.z = math.sin(heading / 2.0)
        ef.pose.orientation.w = math.cos(heading / 2.0)
        ef.relative_to = 'world'

        duration = self.distance / max(self.speed, 1e-3)
        future = self.spawn_cli.call_async(req)
        future.add_done_callback(
            lambda f, n=name, d=duration, sx=x, sy=y, h=heading:
                self.on_spawned(f, n, d, sx, sy, h))

    def on_spawned(self, future, name, duration, x, y, heading):
        result = future.result()
        if result is None or not result.success:
            self.get_logger().error(f'Failed to spawn {name}')
            return
        self.active[name] = self.now_sec() + duration
        self.get_logger().info(
            f'Spawned {name} at ({x:.2f}, {y:.2f}) heading {math.degrees(heading):.0f} deg, '
            f'despawn in {duration:.1f}s')
        self.publish_path(name, x, y, heading, duration)

    def despawn_tick(self):
        now = self.now_sec()
        for name, t_end in list(self.active.items()):
            if now >= t_end:
                del self.active[name]
                self.remove(name)

    def remove(self, name):
        req = DeleteEntity.Request()
        req.entity.name = name
        req.entity.type = Entity.MODEL
        future = self.remove_cli.call_async(req)

        def done(f):
            r = f.result()
            if r is not None and r.success:
                self.get_logger().info(f'Despawned {name}')
            else:
                self.get_logger().error(f'Failed to despawn {name}')
        future.add_done_callback(done)
        return future

    def publish_path(self, name, x, y, heading, duration):
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'obstacle_paths'
        m.id = self.counter
        m.type = Marker.ARROW
        m.action = Marker.ADD
        m.scale.x, m.scale.y, m.scale.z = 0.04, 0.10, 0.12
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.3, 0.1, 0.9
        start = PointStamped().point
        start.x, start.y, start.z = float(x), float(y), 0.05
        end = PointStamped().point
        end.x = float(x + self.distance * math.cos(heading))
        end.y = float(y + self.distance * math.sin(heading))
        end.z = 0.05
        m.points = [start, end]
        secs = int(duration) + 1
        m.lifetime = Duration(sec=secs, nanosec=0)
        self.marker_pub.publish(MarkerArray(markers=[m]))


def _raise_interrupt(signum, frame):
    # Ctrl+C reaches us twice (terminal process group + ros2 launch forwarding):
    # ignore repeats so the shutdown sequence in main() can finish.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def install_signal_handlers():
    """SIGINT/SIGTERM -> KeyboardInterrupt, even if SIGINT was inherited as ignored."""
    signal.signal(signal.SIGINT, _raise_interrupt)
    signal.signal(signal.SIGTERM, _raise_interrupt)


def main(args=None):
    # Handle SIGINT ourselves so leftover obstacles can still be removed on exit.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    install_signal_handlers()
    node = ObstacleSpawner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            for name in list(node.active):
                future = node.remove(name)
                rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
