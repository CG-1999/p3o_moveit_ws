#!/usr/bin/env python3
"""Usage: python3 scene.py add | attach | detach"""
import sys

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

FRAME = "base_link"
# name: (centre, size). Pedestal tops are lowered 5 mm so the resting cube
# is not reported as colliding. The wall is 2 cm thicker on each side.
OBSTACLES = {
    "wall":  ((0.7, 0.0, 1.0),     (1.2, 0.12, 2.0)),
    "box_a": ((0.5, 0.5, 0.2975),  (0.6, 0.6, 0.595)),
    "box_b": ((0.5, -0.5, 0.2975), (0.6, 0.6, 0.595)),
}
CUBE = ((0.27, 0.35, 0.625), (0.05, 0.05, 0.05))
TOUCH_LINKS = ["hand_link"] + [
    f"gripper_{s}_finger{t}_link" for s in ("left", "right") for t in ("", "_tip")
]


def box(name, centre, size):
    obj = CollisionObject(id=name, operation=CollisionObject.ADD)
    obj.header.frame_id = FRAME
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = centre
    pose.orientation.w = 1.0
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
    obj.primitive_poses = [pose]
    return obj


def main():
    action = sys.argv[1]
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True

    if action == "add":
        scene.world.collision_objects = [box(n, *v) for n, v in OBSTACLES.items()]
        scene.world.collision_objects.append(box("cube", *CUBE))
    elif action in ("attach", "detach"):
        held = AttachedCollisionObject(link_name="hand_link", touch_links=TOUCH_LINKS)
        held.object.id = "cube"
        held.object.operation = (
            CollisionObject.ADD if action == "attach" else CollisionObject.REMOVE
        )
        scene.robot_state.attached_collision_objects = [held]
    else:
        sys.exit(__doc__)

    rclpy.init()
    node = rclpy.create_node("scene_setup")
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    if not client.wait_for_service(timeout_sec=10.0):
        sys.exit("move_group is not running")
    future = client.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, future)
    print(action, "ok" if future.result().success else "FAILED")
    rclpy.shutdown()


if __name__ == "__main__":
    main()