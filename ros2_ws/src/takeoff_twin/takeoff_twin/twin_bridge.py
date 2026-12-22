"""Twin bridge: rover/status -> a live 3D rover in RViz.

Run it with:  ros2 launch takeoff_twin twin.launch.py
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

from takeoff_twin.twin_core import JointMapper, JointSmoother, OdomEstimator
from takeoff_twin.twin_core import parse_status, yaw_to_quaternion

WHEEL_RADIUS = 0.03373   # metres, from the CAD
JOINT_NAMES = ['base_yaw', 'elbow_pitch', 'jaw_left',
               'wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr']


class TwinBridge(Node):
    def __init__(self):
        super().__init__('twin_bridge')

        # parameters, values come from config/twin.yaml
        defaults = {
            'rate_hz': 30.0, 'smoothing_s': 0.08, 'stale_after_s': 0.6,
            'base_zero_deg': 90.0, 'base_sign': 1.0, 'base_ratio': 0.5,
            'elbow_zero_deg': 90.0, 'elbow_sign': -1.0, 'elbow_ratio': 0.5,
            'claw_open_deg': 150.0, 'claw_closed_deg': 30.0, 'jaw_open': 0.018,
            'max_speed_mps': 0.8, 'track_width_m': 0.2458, 'turn_slip': 0.7,
        }
        p = {}   # name -> value
        for name in defaults:
            self.declare_parameter(name, defaults[name])
            p[name] = self.get_parameter(name).value
        rate = p['rate_hz']
        self.stale_after = p['stale_after_s']

        self.mapper = JointMapper(p['base_zero_deg'], p['base_sign'], p['base_ratio'],
                                  p['elbow_zero_deg'], p['elbow_sign'], p['elbow_ratio'],
                                  p['claw_open_deg'], p['claw_closed_deg'], p['jaw_open'])
        self.smoother = JointSmoother(p['smoothing_s'])
        self.odom = OdomEstimator(p['max_speed_mps'], p['track_width_m'], p['turn_slip'])

        self.status = None        # last status dict
        self.last_rx = None       # when it came (seconds)
        self.was_stale = True
        self.left_angle = 0.0     # wheel spin angles, just for the look
        self.right_angle = 0.0
        self.last_tick = self.now_s()

        self.create_subscription(String, 'rover/status', self.on_status, 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.path_pub = self.create_publisher(Path, 'twin/path', 10)
        self.label_pub = self.create_publisher(Marker, 'twin/label', 10)
        self.tf = TransformBroadcaster(self)   # sends odom -> base_link
        self.path = Path()
        self.path.header.frame_id = 'odom'
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info('Waiting for rover/status ...')

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_status(self, msg):
        parsed = parse_status(msg.data)
        if parsed is None:   # not a status line, ignore it
            return
        self.status = parsed
        self.last_rx = self.now_s()

    def tick(self):
        # time since the last tick
        now = self.now_s()
        dt = now - self.last_tick
        self.last_tick = now
        if dt < 0.0:
            dt = 0.0
        if dt > 0.2:
            dt = 0.2   # a pause can't teleport the rover

        # stale = nothing heard lately, so freeze
        if self.last_rx is None:
            stale = True
        else:
            age = now - self.last_rx
            stale = age > self.stale_after
        if stale and not self.was_stale:
            self.get_logger().warn('No rover status: freezing the twin')
        if not stale and self.was_stale:
            self.get_logger().info('Rover status flowing: twin is live')
        self.was_stale = stale

        s = self.status
        left = 0.0
        right = 0.0
        if s is not None and not stale:
            left = s['L']
            right = s['R']

        # wheels spin with their side's speed, ghost pose moves
        left_speed = self.odom.wheel_speed(left)
        right_speed = self.odom.wheel_speed(right)
        self.left_angle = wrap(self.left_angle + left_speed / WHEEL_RADIUS * dt)
        self.right_angle = wrap(self.right_angle + right_speed / WHEEL_RADIUS * dt)
        self.odom.step(left, right, dt)

        # arm joints, smoothed
        if s is None:
            arm = [0.0, 0.0, 0.0]   # nothing heard yet: zero pose
        else:
            base = self.mapper.base(s['base'])
            elbow = self.mapper.elbow(s['elbow'])
            jaw = self.mapper.jaw(s['claw'])
            arm = self.smoother.step([base, elbow, jaw], dt)

        stamp = self.get_clock().now().to_msg()
        js = JointState()
        js.header.stamp = stamp
        js.name = JOINT_NAMES
        # same order as JOINT_NAMES: arm, then wheels fl fr rl rr
        js.position = arm + [self.left_angle, self.right_angle, self.left_angle, self.right_angle]
        self.joint_pub.publish(js)

        self.publish_pose(stamp)
        self.publish_label(stamp, s, stale)

    def publish_pose(self, stamp):
        # odom -> base_link: where the ghost rover is
        x = self.odom.x
        y = self.odom.y
        q = yaw_to_quaternion(self.odom.yaw)
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = WHEEL_RADIUS   # wheels sit on the grid
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        self.tf.sendTransform(t)

        # trail: add a point every 1 cm
        if len(self.path.poses) == 0:
            add = True
        else:
            last = self.path.poses[-1].pose.position
            moved = math.hypot(x - last.x, y - last.y)
            add = moved > 0.01
        if add:
            ps = PoseStamped()
            ps.header = t.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation = t.transform.rotation
            self.path.poses.append(ps)
        # keep the last 600 points
        if len(self.path.poses) > 600:
            self.path.poses.pop(0)
        self.path.header.stamp = stamp
        self.path_pub.publish(self.path)

    def publish_label(self, stamp, s, stale):
        # pick the text and colour, same colours as the light bar
        if s is None or stale:
            text = 'NO DATA'
            colour = [0.6, 0.6, 0.6]   # grey
        elif s.get('armed', 0) == 0:
            text = 'NOT ARMED'
            colour = [1.0, 0.2, 0.2]   # red
        elif s.get('acc', 0) == 1:
            text = 'ACCURACY'
            colour = [0.2, 1.0, 0.3]   # green
        else:
            text = 'ARMED'
            colour = [0.3, 0.6, 1.0]   # blue
        if text != 'NO DATA' and s.get('preset', 'none') != 'none':
            text = text + '  preset ' + s['preset']

        # floating text above the rover
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = 'base_link'
        m.ns = 'twin'
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.z = 0.32
        m.pose.orientation.w = 1.0
        m.scale.z = 0.035   # text height
        m.text = text
        m.color.r = colour[0]
        m.color.g = colour[1]
        m.color.b = colour[2]
        m.color.a = 1.0
        self.label_pub.publish(m)


def wrap(angle):
    # keep an angle in -pi..pi
    if angle > math.pi:
        angle -= 2 * math.pi
    if angle < -math.pi:
        angle += 2 * math.pi
    return angle


def main(args=None):
    rclpy.init(args=args)
    node = TwinBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
