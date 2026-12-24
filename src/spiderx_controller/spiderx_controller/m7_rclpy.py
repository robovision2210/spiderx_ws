"""M7 / M9 ROS 2 nodes (SIMULATION scope): leg odometry and the Nav2 command adapter.

LegOdometryNode   /joint_states -> /spiderx/leg_odometry (nav_msgs/Odometry, child dummy_link)
                  m7_leg_odometry.LegOdometry; publishes no TF (the EKF owns odom -> dummy_link).
CmdAdapterNode    /cmd_vel_nav (Nav2) -> /cmd_vel (the M5.5 locomotion node, --turning)
                  m7_cmd_adapter.CmdAdapter; levels read from /spiderx/locomotion/status.

Neither node commands a joint, arms the locomotion node or sends a controller goal.
"""

import json
import math
import time

from spiderx_controller import m55_contract as c55
from spiderx_controller import m7_cmd_adapter as ca
from spiderx_controller import m7_leg_odometry as lo

LEG_ODOMETRY_NODE = 'spiderx_leg_odometry'
CMD_ADAPTER_NODE = 'spiderx_nav_cmd_adapter'
ADAPTER_STATUS_TOPIC = '/spiderx/nav_adapter/status'
BIG = 1.0e6                         # variance of an unmeasured axis


def yaw_quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def _diag6(values):
    cov = [0.0] * 36
    for i, v in enumerate(values):
        cov[7 * i] = float(v)
    return cov


def _params(node, spec):
    return {name: node.declare_parameter(name, default).value for name, default in spec.items()}


class LegOdometryNode:
    PARAMS = {'joint_states_topic': '/joint_states', 'odom_topic': '/spiderx/leg_odometry',
              'odom_frame': 'odom', 'base_frame': 'dummy_link', 'publish_hz': 20.0,
              'stance_height_m': lo.STANCE_HEIGHT_M, 'twist_linear_variance': 2.5e-7,
              'twist_angular_variance': 4.0e-6, 'report_period_s': 10.0}

    def __init__(self, geoms=None, context=None, node_name=LEG_ODOMETRY_NODE,
                 parameter_overrides=None):
        import rclpy
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import JointState
        self.node = rclpy.create_node(node_name, context=context,
                                      parameter_overrides=parameter_overrides or [])
        n = self.node
        self.p = _params(n, self.PARAMS)
        if geoms is None:
            from spiderx_controller import leg_kinematics as lk
            geoms = lk.load_all_geometries()
        self.odo = lo.LegOdometry(geoms, self.p['stance_height_m'])
        self.window = lo.TwistWindow(1.0 / self.p['publish_hz'])
        self.Odometry = Odometry
        lin, ang = self.p['twist_linear_variance'], self.p['twist_angular_variance']
        self.twist_cov = _diag6([lin, lin, BIG, BIG, BIG, ang])
        self.pose_cov = _diag6([BIG, BIG, BIG, BIG, BIG, BIG])   # dead reckoning: not fused
        self.published = 0
        self.pub = n.create_publisher(Odometry, self.p['odom_topic'], 10)
        n.create_subscription(JointState, self.p['joint_states_topic'], self._on_joint_state, 50)
        self._next_report = time.monotonic() + self.p['report_period_s']
        n.get_logger().info(
            f'leg odometry: {self.p["joint_states_topic"]} -> {self.p["odom_topic"]} '
            f'({self.p["odom_frame"]} -> {self.p["base_frame"]}, twist in '
            f'{self.p["base_frame"]}; stance height {self.p["stance_height_m"] * 1000:.2f} mm; '
            f'no TF published)')

    def _on_joint_state(self, msg):
        st = msg.header.stamp
        stamp = st.sec + st.nanosec * 1e-9
        self.odo.update(stamp, msg.name, msg.position)
        if self.odo.stamp == stamp and self.window.due(stamp):
            twist = self.window.take(stamp, self.odo.pose)
            if twist is not None:
                self.publish(msg.header.stamp, twist)
        now = time.monotonic()
        if now >= self._next_report:
            self._next_report = now + self.p['report_period_s']
            self.node.get_logger().info('leg odometry ' + json.dumps(self.summary()))

    def odometry_message(self, stamp_msg, twist):
        m = self.Odometry()
        m.header.stamp = stamp_msg
        m.header.frame_id = self.p['odom_frame']
        m.child_frame_id = self.p['base_frame']
        x, y, yaw = self.odo.pose
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        q = yaw_quaternion(yaw)
        (m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z,
         m.pose.pose.orientation.w) = q
        m.pose.covariance = self.pose_cov
        m.twist.twist.linear.x, m.twist.twist.linear.y = twist[0], twist[1]
        m.twist.twist.angular.z = twist[2]
        m.twist.covariance = self.twist_cov
        return m

    def publish(self, stamp_msg, twist):
        self.pub.publish(self.odometry_message(stamp_msg, twist))
        self.published += 1

    def summary(self):
        return {**self.odo.summary(), 'published': self.published}

    def close(self):
        if self.node is not None:
            self.node.destroy_node()
            self.node = None


class CmdAdapterNode:
    PARAMS = {'nav_cmd_topic': '/cmd_vel_nav', 'cmd_topic': '/cmd_vel',
              'locomotion_status_topic': c55.STATUS_TOPIC, 'publish_hz': 10.0,
              'min_walk_m_s': 0.0, 'min_turn_rad_s': 0.0, 'max_walk_curvature': 4.0,
              'timeout_s': 1.0}

    def __init__(self, context=None, node_name=CMD_ADAPTER_NODE, parameter_overrides=None,
                 clock=time.monotonic):
        import rclpy
        from geometry_msgs.msg import Twist
        from std_msgs.msg import String
        self.node = rclpy.create_node(node_name, context=context,
                                      parameter_overrides=parameter_overrides or [])
        n = self.node
        self.p = _params(n, self.PARAMS)
        if not 0 < self.p['publish_hz'] <= 10.0:
            raise ValueError('publish_hz must be in (0, 10] (the locomotion rate limits)')
        self.clock = clock
        self.Twist, self.String = Twist, String
        self.adapter = None
        self.levels_problem = 'no locomotion status yet'
        self.published = 0
        self.last_kind = None
        self.pub = n.create_publisher(Twist, self.p['cmd_topic'], 10)
        self.status_pub = n.create_publisher(String, ADAPTER_STATUS_TOPIC, 10)
        n.create_subscription(Twist, self.p['nav_cmd_topic'], self._on_nav, 10)
        n.create_subscription(String, self.p['locomotion_status_topic'], self._on_status, 10)
        n.create_timer(1.0 / self.p['publish_hz'], self._tick)
        n.create_timer(1.0, self._publish_status)

    def _on_status(self, msg):
        if self.adapter is not None:
            return
        try:
            st = json.loads(msg.data)
            walk = st['levels_m_s']
            turning = st.get('turning')
            if not turning:
                self.levels_problem = ('the locomotion node runs without --turning: '
                                       'in-place turning is unavailable')
                return
            steering = st.get('steering')        # only with --steering
            arcs = None if not steering else [(a['speed_m_s'], a['rate_rad_s'])
                                              for a in steering['arcs']]
            opt = {k: self.p[k] or None for k in ('min_walk_m_s', 'min_turn_rad_s')}
            self.adapter = ca.CmdAdapter(walk, turning['rates_rad_s'], opt['min_walk_m_s'],
                                         opt['min_turn_rad_s'], self.p['max_walk_curvature'],
                                         self.p['timeout_s'], arcs=arcs)
        except (ValueError, KeyError, TypeError) as e:
            self.levels_problem = f'unusable locomotion status: {e!r}'
            return
        self.levels_problem = None
        self.node.get_logger().info('nav command adapter ready: ' +
                                    json.dumps(self.adapter.describe()))

    def _on_nav(self, msg):
        if self.adapter is not None:
            self.adapter.on_nav(self.clock(), msg.linear.x, msg.angular.z)

    def _tick(self):
        if self.adapter is None:
            return                      # publish nothing until the levels are known
        kind, lx, az = self.adapter.output(self.clock())
        out = self.Twist()
        out.linear.x, out.angular.z = lx, az
        self.pub.publish(out)
        self.published += 1
        if kind != self.last_kind:
            self.last_kind = kind
            self.node.get_logger().info(f'adapter output {kind} (linear.x {lx:.6f} m/s, '
                                        f'angular.z {az:.6f} rad/s)')

    def status(self):
        return {'schema': ca.SCHEMA, 'ready': self.adapter is not None,
                'problem': self.levels_problem, 'published': self.published,
                'last_kind': self.last_kind,
                'config': None if self.adapter is None else self.adapter.describe(),
                'counts': None if self.adapter is None else dict(self.adapter.counts)}

    def _publish_status(self):
        self.status_pub.publish(self.String(data=json.dumps(self.status(), sort_keys=True)))

    def close(self):
        if self.node is not None:
            self.node.destroy_node()
            self.node = None


def _spin(make):
    import sys
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    rclpy.init(args=sys.argv)
    obj = None
    try:
        obj = make()
        executor = SingleThreadedExecutor()
        executor.add_node(obj.node)
        try:
            executor.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    finally:
        if obj is not None:
            obj.close()
        rclpy.try_shutdown()
    return 0


def leg_odometry_main():
    return _spin(LegOdometryNode)


def cmd_adapter_main():
    return _spin(CmdAdapterNode)


__all__ = ['LegOdometryNode', 'CmdAdapterNode', 'leg_odometry_main', 'cmd_adapter_main',
           'yaw_quaternion', 'ADAPTER_STATUS_TOPIC', 'LEG_ODOMETRY_NODE', 'CMD_ADAPTER_NODE']
