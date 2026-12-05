import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class SafetyControllerNode(Node):
    def __init__(self):
        super().__init__('amr_safety_controller')
        # Subscribe to 2D LiDAR scan data
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        # Publish velocity commands to control the robot
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.stop_distance = 0.35      # meters (Emergency stop threshold)
        self.slow_distance = 0.80      # meters (Speed scaling threshold)
        self.nominal_speed = 0.22      # m/s
        self.get_logger().info('AMR LiDAR Safety Controller Node Started.')

    def scan_callback(self, msg: LaserScan):
        # Extract front-facing LiDAR rays (-30 deg to +30 deg)
        num_readings = len(msg.ranges)
        if num_readings == 0:
            return

        front_sector = msg.ranges[0:30] + msg.ranges[-30:]
        valid_ranges = [
            r for r in front_sector
            if not math.isinf(r) and not math.isnan(r) and r > msg.range_min
        ]

        if not valid_ranges:
            return

        min_dist = min(valid_ranges)
        cmd = Twist()

        if min_dist < self.stop_distance:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.5  # Rotate in place to clear obstacle
            self.get_logger().warn(
                f'EMERGENCY STOP: Obstacle at {min_dist:.2f} m! Rotating clear.'
            )
        elif min_dist < self.slow_distance:
            # Linearly scale speed based on proximity
            scale = (min_dist - self.stop_distance) / (self.slow_distance - self.stop_distance)
            cmd.linear.x = max(0.05, self.nominal_speed * scale)
            cmd.angular.z = 0.0
            self.get_logger().info(
                f'CAUTION: Obstacle at {min_dist:.2f} m. Scaling speed to {cmd.linear.x:.2f} m/s.'
            )
        else:
            cmd.linear.x = self.nominal_speed
            cmd.angular.z = 0.0

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop_msg = Twist()
        node.cmd_pub.publish(stop_msg)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
