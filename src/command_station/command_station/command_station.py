#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from robot_interfaces.msg import PoseCommand

class CommandStation(Node):
    def __init__(self):
        super().__init__("command_station")
        self.pose_publisher_ = self.create_publisher(PoseCommand, 'pose_command', 10)
        self.pose_subscriber_ = self.create_subscription(PoseCommand, 'sensor_channel', self.callback_pose_subscriber, 10)


    def callback_pose_subscriber(self, msg:PoseCommand):
        self.get_logger().info("Receiving commands")
        self.PosePublisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = CommandStation()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()
