#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint
from moveit_msgs.srv import ApplyPlanningScene

from geometry_msgs.msg import PoseStamped
from shape_msgs.msg import SolidPrimitive
from sensor_msgs.msg import JointState


class MoveItClient(Node):

    def __init__(self):
        super().__init__('moveit_client')

        self._action_client = ActionClient(self, MoveGroup, '/move_action')

        # Servicio para escena
        self.scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

        self.get_logger().info("Esperando a MoveIt...")
        self._action_client.wait_for_server()
        self.scene_client.wait_for_service()

        self.group = "hand"
        self.ee = "hand_tcp"

        self.add_cylinder()
        self.run_sequence()

    def add_cylinder(self):

        from moveit_msgs.msg import CollisionObject, PlanningScene
        from moveit_msgs.msg import PlanningSceneWorld

        co = CollisionObject()
        co.id = "bote"
        co.header.frame_id = "base_link"

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.CYLINDER
        primitive.dimensions = [0.08, 0.02]

        pose = PoseStamped()
        pose.header.frame_id = "base_link"
        pose.pose.position.x = 0.37
        pose.pose.position.y = 0.0
        pose.pose.position.z = 0.04
        pose.pose.orientation.w = 1.0

        co.primitives.append(primitive)
        co.primitive_poses.append(pose.pose)
        co.operation = CollisionObject.ADD

        scene = PlanningScene()
        scene.world.collision_objects.append(co)
        scene.is_diff = True

        req = ApplyPlanningScene.Request()
        req.scene = scene

        self.scene_client.call_async(req)

        self.get_logger().info("Cilindro añadido")

    def attach_object(self):

        from moveit_msgs.msg import CollisionObject, AttachedCollisionObject, PlanningScene

        aco = AttachedCollisionObject()
        aco.link_name = self.ee
        aco.object.id = "bote"
        aco.object.operation = CollisionObject.ADD

        scene = PlanningScene()
        scene.robot_state.attached_collision_objects.append(aco)
        scene.is_diff = True

        req = ApplyPlanningScene.Request()
        req.scene = scene

        self.scene_client.call_async(req)

        self.get_logger().info("Objeto ATTACHED")

    def detach_object(self):

        from moveit_msgs.msg import CollisionObject, AttachedCollisionObject, PlanningScene

        aco = AttachedCollisionObject()
        aco.link_name = self.ee
        aco.object.id = "bote"
        aco.object.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.robot_state.attached_collision_objects.append(aco)
        scene.is_diff = True

        req = ApplyPlanningScene.Request()
        req.scene = scene

        self.scene_client.call_async(req)

        self.get_logger().info("Objeto DETACHED")


    def create_goal(self, x, y, z):

        goal_msg = MoveGroup.Goal()
        goal_msg.request.group_name = self.group

        pose = PoseStamped()
        pose.header.frame_id = "base_link"

        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = float(z)
        pose.pose.orientation.w = 1.0

        constraints = Constraints()

        pos_constraint = PositionConstraint()
        pos_constraint.header = pose.header
        pos_constraint.link_name = self.ee

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.02, 0.02, 0.02]

        pos_constraint.constraint_region.primitives.append(box)
        pos_constraint.constraint_region.primitive_poses.append(pose.pose)
        pos_constraint.weight = 1.0

        ori_constraint = OrientationConstraint()
        ori_constraint.header = pose.header
        ori_constraint.link_name = self.ee
        ori_constraint.orientation = pose.pose.orientation
        ori_constraint.absolute_x_axis_tolerance = 0.5
        ori_constraint.absolute_y_axis_tolerance = 0.5
        ori_constraint.absolute_z_axis_tolerance = 0.5
        ori_constraint.weight = 1.0

        constraints.position_constraints.append(pos_constraint)
        constraints.orientation_constraints.append(ori_constraint)

        goal_msg.request.goal_constraints.append(constraints)

        return goal_msg

    def send(self, goal):

        self.get_logger().info("Moviendo robot...")
        future = self._action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

    def gripper(self, open=True):

        goal_msg = MoveGroup.Goal()
        goal_msg.request.group_name = self.group

        js = JointState()
        js.name = ["joint1","joint2","joint3","joint4","joint5","gripper_joint"]

        js.position = [0.0,0.0,0.0,0.0,0.0, 0.04 if open else 0.0]

        goal_msg.request.start_state.joint_state = js

        self._action_client.send_goal_async(goal_msg)


    def run_sequence(self):

        # 1. ENCIMA
        self.send(self.create_goal(0.37, 0.0, 0.25))

        # 2. ABRIR
        self.gripper(True)

        # 3. BAJAR
        self.send(self.create_goal(0.37, 0.0, 0.10))
        self.send(self.create_goal(0.37, 0.0, 0.05))

        # 4. CERRAR + ATTACH
        self.gripper(False)
        self.attach_object()

        # 5. SUBIR
        self.send(self.create_goal(0.37, 0.0, 0.25))

        # 6. IR A DESTINO
        self.send(self.create_goal(0.25, 0.30, 0.25))

        # 7. BAJAR
        self.send(self.create_goal(0.25, 0.30, 0.05))

        # 8. ABRIR + DETACH
        self.gripper(True)
        self.detach_object()

        # 9. SUBIR
        self.send(self.create_goal(0.25, 0.30, 0.25))

        self.get_logger().info("FIN")


def main():
    rclpy.init()
    node = MoveItClient()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
