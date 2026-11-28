#!/usr/bin/env python3
import rclpy
import threading
import numpy as np
from markers import *          # reutiliza tu markers.py del lab
from lab4functions import *
from sensor_msgs.msg import JointState


def main():

    rclpy.init()
    node = rclpy.create_node('ForwardKinematics_Brazo')
    pub = node.create_publisher(JointState, 'joint_states', 10)

    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()

    marker = FrameMarker(node)

    jnames = [
        'base_limb01',
        'limb01_limb02',
        'limb02_limb03',
        'limb03_limb04'
    ]

    # ===============================
    # 1. Configuración de referencia
    # ===============================
    q_ref = np.array([0.0,0.0,0.0, 0.0])   # puedes probar otras luego
    xdes = np.array([-0.3, -0.3, 0.223])
    T_ref = fkine_brazo(q_ref)
    xdes = T_ref[0:3, 3]

    print("q_ref = ", np.round(q_ref, 3))
    print("xdes (FK(q_ref)) = ", np.round(xdes, 3))

    # Semilla para IK (un poco perturbada)
    q0 = q_ref + np.array([0.1, -0.1, 0.05, 0.0])

    # ===============================
    # 2. IK numérica hacia xdes
    # ===============================
    q1 = ikine3(xdes, q0)
    print("Solución IK (q1) = ")
    print(np.round(q1, 3))

    # 3. Comprobar FK con q1
    T1 = fkine_brazo(q1)
    x1 = T1[0:3, 3].flatten()
    print("x1 = FK(q1) = ", np.round(x1, 3))

    pose1 = TF2xyzquat(T1)
    print("Pose (xyz + quat) = ")
    print(np.round(pose1, 3))

    # ===============================
    # 4. Publicar q1 y el marcador
    # ===============================
    jstate = JointState()
    jstate.name = jnames
    jstate.position = q1.tolist()

    rate = node.create_rate(20)

    while rclpy.ok():
        jstate.header.stamp = node.get_clock().now().to_msg()
        pub.publish(jstate)

        marker.setPose(pose1)
        marker.publish()

        rate.sleep()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

