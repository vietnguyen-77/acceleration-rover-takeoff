"""Fake rover: publishes made-up status lines so we can test without the ESP32.

Run it with:  ros2 run takeoff_twin fake_rover
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from takeoff_twin.twin_core import format_status, routine


class FakeRover(Node):
    def __init__(self):
        super().__init__('fake_rover')
        self.pub = self.create_publisher(String, 'rover/status', 10)
        self.start = self.get_clock().now()
        self.create_timer(0.1, self.tick)   # every 0.1 s = 10 times a second
        self.get_logger().info('Publishing a fake rover on rover/status (24 s loop)')

    def tick(self):
        # how many seconds since the node started
        elapsed = (self.get_clock().now() - self.start).nanoseconds / 1e9
        state = routine(elapsed)          # what the rover is doing right now
        line = format_status(**state)     # turn it into a status line
        self.pub.publish(String(data=line))


def main(args=None):
    rclpy.init(args=args)
    node = FakeRover()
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