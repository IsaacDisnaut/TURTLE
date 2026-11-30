"""Closed-loop velocity PID for TurtleBot3.

Sits at the very end of the Nav2 command chain:

    controller(DWB/MPPI) -> velocity_smoother -> collision_monitor -> cmd_vel_ref
        -> [velocity_pid_node] -> cmd_vel -> robot

For each axis (linear x, angular z):
    u = kff*ref + kp*e + ki*integral(e) - kd*d(meas)/dt,  e = ref - meas
where `meas` comes from the EKF (odometry/filtered) or raw wheel odometry.

Safety rules:
  * Reference ~0 on both axes (e.g. collision_monitor STOP) -> output exactly 0 at once,
    integrators reset. The PID never delays a stop.
  * No reference for `cmd_timeout` -> publish zeros for `stop_pub_duration`, then go
    silent so teleop can use /cmd_vel.
  * Stale feedback -> fall back to feed-forward only (open loop) and warn.

Gains can be tuned live:  ros2 param set /velocity_pid linear.kp 0.8
"""

import signal

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray

from turtlebot3_reactive_nav.pid import PID

GAIN_KEYS = ('kp', 'ki', 'kd', 'kff', 'i_limit', 'out_limit')


class VelocityPidNode(Node):

    def __init__(self):
        super().__init__('velocity_pid')

        p = self.declare_parameter
        self.input_topic = p('input_topic', 'cmd_vel_ref').value
        self.output_topic = p('output_topic', 'cmd_vel').value
        self.feedback_topic = p('feedback_topic', 'odometry/filtered').value
        self.stamped = p('stamped', True).value
        self.frame_id = p('frame_id', 'base_footprint').value
        self.rate = p('rate', 50.0).value
        self.cmd_timeout = p('cmd_timeout', 0.5).value
        self.feedback_timeout = p('feedback_timeout', 0.3).value
        self.stop_pub_duration = p('stop_pub_duration', 0.5).value
        self.zero_threshold = p('zero_threshold', 1e-3).value
        d_alpha = p('d_filter_alpha', 0.3).value

        defaults = {
            'linear': dict(kp=0.5, ki=1.0, kd=0.0, kff=1.0, i_limit=0.1, out_limit=0.22),
            'angular': dict(kp=0.5, ki=1.0, kd=0.0, kff=1.0, i_limit=0.5, out_limit=1.5),
        }
        self.pids = {}
        for axis, gains in defaults.items():
            values = {k: float(p(f'{axis}.{k}', v).value) for k, v in gains.items()}
            self.pids[axis] = PID(d_alpha=d_alpha, **values)
        self.add_on_set_parameters_callback(self.on_params)

        self.ref = (0.0, 0.0)
        self.ref_time = None
        self.meas = (0.0, 0.0)
        self.meas_time = None
        self.last_step_time = None
        self.active = False

        msg_type = TwistStamped if self.stamped else Twist
        self.cmd_pub = self.create_publisher(msg_type, self.output_topic, 10)
        self.debug_pub = self.create_publisher(Float64MultiArray, '~/debug', 10)
        self.create_subscription(msg_type, self.input_topic, self.ref_cb, 10)
        self.create_subscription(
            Odometry, self.feedback_topic, self.feedback_cb, qos_profile_sensor_data)
        self.create_timer(1.0 / self.rate, self.control_loop)

        self.get_logger().info(
            f'Velocity PID: {self.input_topic} -> {self.output_topic}, '
            f'feedback {self.feedback_topic}, {"TwistStamped" if self.stamped else "Twist"}')

    # ---------------------------------------------------------------- params
    def on_params(self, params):
        for prm in params:
            axis, _, key = prm.name.partition('.')
            if axis in self.pids and key in GAIN_KEYS:
                if prm.type_ not in (prm.Type.DOUBLE, prm.Type.INTEGER):
                    return SetParametersResult(successful=False, reason=f'{prm.name} must be numeric')
                setattr(self.pids[axis], key, float(prm.value))
                self.get_logger().info(f'{prm.name} = {prm.value}')
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------- callbacks
    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def ref_cb(self, msg):
        twist = msg.twist if self.stamped else msg
        self.ref = (twist.linear.x, twist.angular.z)
        self.ref_time = self.now_sec()

    def feedback_cb(self, msg):
        self.meas = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.meas_time = self.now_sec()

    def publish_cmd(self, v, w):
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            twist = msg.twist
        else:
            msg = Twist()
            twist = msg
        twist.linear.x = float(v)
        twist.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def reset_pids(self):
        for pid in self.pids.values():
            pid.reset()

    def control_loop(self):
        t = self.now_sec()
        if t <= 0.0:
            return
        dt = 0.0 if self.last_step_time is None else t - self.last_step_time
        self.last_step_time = t

        # No reference: stop briefly, then release /cmd_vel.
        if self.ref_time is None or t - self.ref_time > self.cmd_timeout:
            if self.active:
                self.reset_pids()
                if self.ref_time is None or t - self.ref_time < self.cmd_timeout + self.stop_pub_duration:
                    self.publish_cmd(0.0, 0.0)
                else:
                    self.active = False
            return
        self.active = True

        ref_v, ref_w = self.ref
        # Hard stop passes straight through.
        if abs(ref_v) < self.zero_threshold and abs(ref_w) < self.zero_threshold:
            self.reset_pids()
            self.publish_cmd(0.0, 0.0)
            return

        if self.meas_time is None or t - self.meas_time > self.feedback_timeout:
            self.get_logger().warn(
                f'No feedback on {self.feedback_topic}; running feed-forward only',
                throttle_duration_sec=5.0)
            self.reset_pids()
            lin, ang = self.pids['linear'], self.pids['angular']
            v = max(-lin.out_limit, min(lin.out_limit, lin.kff * ref_v))
            w = max(-ang.out_limit, min(ang.out_limit, ang.kff * ref_w))
            self.publish_cmd(v, w)
            return

        meas_v, meas_w = self.meas
        v, ev = self.pids['linear'].step(ref_v, meas_v, dt)
        w, ew = self.pids['angular'].step(ref_w, meas_w, dt)
        self.publish_cmd(v, w)

        dbg = Float64MultiArray()
        # [ref_v, meas_v, cmd_v, err_v, ref_w, meas_w, cmd_w, err_w]
        dbg.data = [ref_v, meas_v, v, ev, ref_w, meas_w, w, ew]
        self.debug_pub.publish(dbg)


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
    # Handle SIGINT ourselves so the context is still valid for the final stop command.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    install_signal_handlers()
    node = VelocityPidNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_cmd(0.0, 0.0)   # leave the robot stopped
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
