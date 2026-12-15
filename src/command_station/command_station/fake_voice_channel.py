#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from robot_interfaces.srv import VoiceCommand

class FakeVoiceCommand(Node):
    def __init__(self):
        super().__init__("fake_voice_command")
        self.pub_ = self.create_client(VoiceCommand, "voice_command",)


def main(args=None):
    rclpy.init(args=args)
    node = FakeVoiceCommand()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()   