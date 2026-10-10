import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker


class PositionDot(Node):

    def __init__(self):
        super().__init__('position_dot')

        self.pub = self.create_publisher(Marker, 'robot_position_marker', 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.odom_cb, 10)

    def odom_cb(self, msg):
        m = Marker()
        m.header.frame_id = msg.header.frame_id
        m.header.stamp = msg.header.stamp

        m.ns = 'robot_position'
        m.id = 0  # constant id -> replaces previous marker instead of adding a new one
        m.type = Marker.SPHERE
        m.action = Marker.ADD

        m.pose = msg.pose.pose

        m.scale.x = 0.15
        m.scale.y = 0.15
        m.scale.z = 0.15

        m.color.r = 0.0
        m.color.g = 0.6
        m.color.b = 1.0
        m.color.a = 1.0

        m.lifetime.sec = 0
        m.lifetime.nanosec = 0

        self.pub.publish(m)


def main():
    rclpy.init()
    node = PositionDot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
