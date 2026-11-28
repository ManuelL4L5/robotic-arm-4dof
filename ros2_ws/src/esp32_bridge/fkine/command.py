#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np

from sensor_msgs.msg import JointState
from markers import FrameMarker
from lab4functions import fkine_brazo, ikine3, TF2xyzquat


class BrazoNode(Node):
    def __init__(self):
        super().__init__('ForwardKinematics_Brazo')

        # OJO: usa el MISMO tópico que usabas en la terminal.
        # En tu captura: /joint_commands
        self.pub = self.create_publisher(JointState, '/joint_commands', 10)

        self.marker = FrameMarker(self)

        self.jnames = [
            'base_limb01',
            'limb01_limb02',
            'limb02_limb03',
            'limb03_limb04'
        ]

        # ===============================
        # 1. Calcular q1 (IK numérica)
        # ===============================
        q_ref = np.array([np.pi/6, 0.5, 0.5, 0.0])
        T_ref = fkine_brazo(q_ref)
        xdes = T_ref[0:3, 3]
        
        q_ref = np.array([0.,0.,0.,0.])
        xdes = np.array([0.0, 0.0, 0.6])

        self.get_logger().info(f"q_ref = {np.round(q_ref, 3)}")
        self.get_logger().info(f"xdes (FK(q_ref)) = {np.round(xdes, 3)}")

        q0 = q_ref + np.array([0.1, -0.1, 0.05, 0.0])
        self.q1 = ikine3(xdes, q0)

        self.get_logger().info(f"Solución IK (q1) = {np.round(self.q1, 3)}")

        T1 = fkine_brazo(self.q1)
        x1 = T1[0:3, 3].flatten()
        self.get_logger().info(f"x1 = FK(q1) = {np.round(x1, 3)}")

        self.pose1 = TF2xyzquat(T1)
        self.get_logger().info(f"Pose (xyz + quat) = {np.round(self.pose1, 3)}")

        # Timer a 20 Hz para publicar continuamente
        self.timer = self.create_timer(1.0 / 20.0, self.timer_callback)

    def timer_callback(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.jnames
        
        msg.position = self.q1.tolist()
        # (Opcional pero recomendable: que tengan misma longitud)
        msg.velocity = [0.0] * len(self.jnames)
        msg.effort   = [0.0] * len(self.jnames)

        self.pub.publish(msg)

        # Actualizar marcador en RViz
        self.marker.setPose(self.pose1)
        self.marker.publish()


def main():
    rclpy.init()
    node = BrazoNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
