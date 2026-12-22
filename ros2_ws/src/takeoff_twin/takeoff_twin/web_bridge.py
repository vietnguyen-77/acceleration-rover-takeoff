"""Web bridge: the link between the rover and ROS 2.

The rover (firmware TUNING_MODE 1) serves /status and /cmd on its own Wi-Fi.
This node turns them into ROS 2 topics:

  rover/status  (published)   the status line, polled from GET /status
  rover/cmd     (subscribed)  each message is sent as GET /cmd?c=<text>
  rover/reply   (published)   the reply lines from that command
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from takeoff_twin.web_link import WebLink


class WebBridge(Node):
    def __init__(self):
        super().__init__('web_bridge')

        # parameters (change with --ros-args -p base_url:=...)
        self.declare_parameter('base_url', 'http://192.168.4.1')
        self.declare_parameter('status_hz', 10.0)
        url = self.get_parameter('base_url').value
        hz = float(self.get_parameter('status_hz').value)

        self.link = WebLink(url)

        self.status_pub = self.create_publisher(String, 'rover/status', 10)
        self.reply_pub = self.create_publisher(String, 'rover/reply', 10)
        self.create_subscription(String, 'rover/cmd', self.on_cmd, 10)
        self.create_timer(1.0 / hz, self.poll_status)

        self.reachable = None   # None = don't know yet, then True / False
        self.get_logger().info('Polling %s (join the TakeoffTune Wi-Fi first)' % url)

    def poll_status(self):
        """Timer callback: fetch one status line and publish it."""
        try:
            line = self.link.status()
            if line:
                self.status_pub.publish(String(data=line))
            self.set_reachable(True)
        except OSError as e:   # rover off, or laptop not on its Wi-Fi
            self.set_reachable(False, str(e))

    def on_cmd(self, msg):
        """Subscription callback: msg.data is a command like 'max_speed=0.8'."""
        try:
            lines = self.link.command(msg.data)
        except OSError as e:
            lines = ['error: rover not reachable (%s)' % e]
        for line in lines:
            self.reply_pub.publish(String(data=line))

    def set_reachable(self, ok, why=''):
        """Log only when reachability changes, so the terminal isn't flooded."""
        if ok != self.reachable:
            if ok:
                self.get_logger().info('Rover reachable')
            else:
                self.get_logger().warn('Rover not reachable: %s' % why)
            self.reachable = ok


def main(args=None):
    rclpy.init(args=args)
    node = WebBridge()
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