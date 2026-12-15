#!/usr/bin/env python3
"""Part 2: accept each command once, then publish the matching PoseCommand."""
import rclpy
from rclpy.node import Node
from robot_interfaces.msg import PoseCommand
from robot_interfaces.srv import VoiceCommand
from std_srvs.srv import Trigger

ACTION_TOPICS = {
    "pick": "pick_command",
    "place": "place_command",
    "move": "pose_command",
    "approach": "pose_command",
}

# Side grasp: back away along -x, not upwards
APPROACH_OFFSET_X = -0.087
APPROACH_OFFSET_Z = 0.025

POSES = {
    "object":      (0.265,  0.35, 0.632, 1.6944, 0.0, 1.5708),
    "destination": (0.265, -0.35, 0.637, 1.6944, 0.0, 1.5708),
}

# Spoken phrase -> (action, pose name)
COMMANDS = {
    "object":            ("approach", "object"),
    "pick the object":   ("pick", "object"),
    "place the object":  ("place", "destination"),
    "go to destination": ("move", "destination"),
}


class CommandDispatcherNode(Node):
    def __init__(self):
        super().__init__("command_dispatcher_node")
        self.pubs = {
            topic: self.create_publisher(PoseCommand, topic, 10)
            for topic in set(ACTION_TOPICS.values())
        }
        self.last_command = None
        self.create_service(VoiceCommand, "voice_command", self.on_command)
        self.create_service(Trigger, "reset_command", self.on_reset)
        self.get_logger().info("Waiting for voice commands")

    def reply(self, response, accepted: bool, text: str):
        response.accepted, response.message = accepted, text
        self.get_logger().info(text)
        return response

    def on_reset(self, request, response):
        self.last_command = None
        response.success, response.message = True, "Last command cleared"
        return response

    def on_command(self, request, response):
        command = request.command
        if command not in COMMANDS:
            return self.reply(response, False, f"Unknown command: '{command}'")
        if command == self.last_command:
            return self.reply(response, False, f"Already accepted: '{command}'")
        action, pose_name = COMMANDS[command]
        x, y, z, roll, pitch, yaw = POSES[pose_name]
        if action == "approach":
            x += APPROACH_OFFSET_X
            z += APPROACH_OFFSET_Z

        msg = PoseCommand()
        msg.x, msg.y, msg.z = float(x), float(y), float(z)
        msg.roll, msg.pitch, msg.yaw = float(roll), float(pitch), float(yaw)
        msg.cartesian_path = False

        topic = ACTION_TOPICS[action]
        self.pubs[topic].publish(msg)
        self.get_logger().info(
            f"Sent {action} '{pose_name}' to {topic}: "
            f"({msg.x:.3f}, {msg.y:.3f}, {msg.z:.3f})")
        self.last_command = command
        return self.reply(response, True, f"Accepted: '{command}'")


def main():
    rclpy.init()
    node = CommandDispatcherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()