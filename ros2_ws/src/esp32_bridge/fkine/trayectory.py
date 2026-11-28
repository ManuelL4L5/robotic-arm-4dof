#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np

from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from markers import FrameMarker
from lab4functions import fkine_brazo, ikine3, TF2xyzquat


class CartesianTrajNode(Node):
    def __init__(self):
        super().__init__('cartesian_traj_node')

        # Publisher hacia el bridge (y RViz)
        self.pub = self.create_publisher(JointState, '/joint_commands', 10)
        self.marker = FrameMarker(self)

        # Publisher para el gripper (0–100 %)
        self.grip_pub = self.create_publisher(Float32, 'gripper_percent', 10)

        # Nombres de juntas EXACTOS (tu URDF)
        self.jnames = [
            'base_limb01',
            'limb01_limb02',
            'limb02_limb03',
            'limb03_limb04'
        ]

        # ============= PARÁMETROS GLOBALES DE TIEMPO =============
        self.freq = 50.0        # [Hz]
        self.dt   = 1.0 / self.freq

        # ===================== WAYPOINTS =========================
        # Ahora: P0..P8 (9 puntos)
        self.waypoints = [
            np.array([0.0,  0.3, 0.45]),   # P0: home inicial
            np.array([0.0,  0.52, 0.20]),  # P1: bajar a coger
            np.array([0.0,  0.33, 0.45]),  # P2: subir con objeto
            np.array([0.33, 0.1,  0.45]),  # P3: llevar hacia un lado
            np.array([0.40, 0.1,  0.46]),  # P4: intermedio 1 (alto)
            np.array([0.46, 0.1,  0.45]),  # P5: nuevo intermedio 1.1
            np.array([0.39, 0.1,  0.50]),  # P6: nuevo intermedio 1.2
            np.array([0.33, 0.1,  0.45]),  # P7: dejar objeto (antes P5)
            np.array([0.0,  0.3,  0.45])   # P8: regresar a home (antes P6)
        ]

        # ====== TIEMPO DE MOVIMIENTO ENTRE WAYPOINTS (seg) =======
        # [P0→P1, P1→P2, P2→P3, P3→P4, P4→P5, P5→P6, P6→P7, P7→P8]
        self.move_times = [2.0, 3.0, 3.0, 1.0, 1.0, 1.5, 2.0, 1.5]

        # ====== TIEMPO QUE PERMANECE EN CADA POSICIÓN (seg) ======
        # [P0,   P1,   P2,   P3,   P4,   P5,   P6,   P7,   P8]
        # Mantengo lo que tenías y añado hold para P5 y P6 nuevos
        self.hold_times = [20.0, 14.0, 8.0, 3.0, 6.0, 3.0, 3.0, 5.0, 1.0]

        # Adivina inicial
        q_init = np.array([0.0, 0.0, 0.0, 0.0])

        # Lista de índices donde empieza el hold de cada Pi
        self.wp_start_indices = None

        # ====== PRE-CÁLCULO DE TODA LA TRAYECTORIA ======
        self.q_traj, self.pose_traj = self.plan_multi_segment(
            self.waypoints,
            self.move_times,
            self.hold_times,
            q_init
        )

        self.get_logger().info(f"Trayectoria total con {len(self.q_traj)} puntos.")

        # ====== EVENTOS DE GRIPPER (índices en la trayectoria) ======
        # CIERRE en waypoint índice 1 (igual que antes)
        idx_P2 = self.wp_start_indices[1]
        hold_P2_samples = int(self.hold_times[1] * self.freq)
        close_offset = min(int(12.0 * self.freq), max(0, hold_P2_samples - 1))
        self.close_step = idx_P2 + close_offset

        # APERTURA en waypoint índice 4 (el mismo P4 de antes, ahora con nuevos puntos después)
        idx_P5 = self.wp_start_indices[5]
        hold_P5_samples = int(self.hold_times[5] * self.freq)
        open_offset = min(int(16.0 * self.freq), max(0, hold_P5_samples - 1))
        self.open_step = idx_P5 + open_offset

        self.get_logger().info(
            f"Gripper se CERRARÁ en índice {self.close_step} (P1/P2 + offset), "
            f"y se ABRIRÁ en índice {self.open_step} (P4 + offset)."
        )

        # Índice de muestreo actual
        self.k = 0

        # Timer para publicar a freq Hz
        self.timer = self.create_timer(self.dt, self.timer_callback)

    # =========================================================
    #   Planificador de múltiples segmentos cartesianos
    # =========================================================
    def plan_multi_segment(self, waypoints, move_times, hold_times, q_init):
        assert len(waypoints) >= 1
        assert len(move_times) == len(waypoints) - 1
        assert len(hold_times) == len(waypoints)

        q_list = []
        pose_list = []

        wp_start_indices = [0] * len(waypoints)

        # 1) IK al primer waypoint P0
        x0 = waypoints[0]
        q_prev = ikine3(x0, q_init)
        T0 = fkine_brazo(q_prev)
        pose0 = TF2xyzquat(T0)

        idx_global = 0

        # 2) Hold inicial en P0
        wp_start_indices[0] = idx_global
        N_hold0 = int(hold_times[0] * self.freq)
        for _ in range(N_hold0):
            q_list.append(q_prev.copy())
            pose_list.append(pose0.copy())
            idx_global += 1

        # 3) Para cada segmento Pi -> P(i+1)
        for i in range(len(waypoints) - 1):
            x_start = waypoints[i]
            x_goal  = waypoints[i + 1]
            T_move  = move_times[i]

            self.get_logger().info(
                f"Planificando segmento {i}: {x_start} -> {x_goal} en {T_move}s"
            )

            seg_q, seg_pose, q_end = self.plan_segment(
                x_start, x_goal, q_prev, T_move
            )

            for qk, pk in zip(seg_q, seg_pose):
                q_list.append(qk)
                pose_list.append(pk)
                idx_global += 1

            q_prev = q_end

            N_hold = int(hold_times[i+1] * self.freq)

            wp_start_indices[i+1] = idx_global

            T_wp = fkine_brazo(q_prev)
            pose_wp = TF2xyzquat(T_wp)
            for _ in range(N_hold):
                q_list.append(q_prev.copy())
                pose_list.append(pose_wp.copy())
                idx_global += 1

        self.wp_start_indices = wp_start_indices

        return q_list, pose_list

    # =========================================================
    #   Planificador de un segmento cartesiano (línea recta)
    # =========================================================
    def plan_segment(self, x_start, x_goal, q_init, T_move):
        N = max(2, int(T_move * self.freq))
        q_list = []
        pose_list = []

        q_prev = q_init.copy()

        for k in range(N):
            s = k / (N - 1)
            x_des = x_start + s * (x_goal - x_start)

            q_k = ikine3(x_des, q_prev)

            q_list.append(q_k)
            T_k = fkine_brazo(q_k)
            pose_k = TF2xyzquat(T_k)
            pose_list.append(pose_k)

            q_prev = q_k

        return q_list, pose_list, q_prev

    # =========================================================
    #   Publicación en /joint_commands + comandos al gripper
    # =========================================================
    def timer_callback(self):
        # Índice actual a usar (si ya terminamos, clavar en el último)
        if self.k >= len(self.q_traj):
            idx = len(self.q_traj) - 1
        else:
            idx = self.k

        # EVENTOS DE GRIPPER
        if idx == self.close_step:
            msg_g = Float32()
            msg_g.data = 75.0   # porcentaje de cierre
            self.grip_pub.publish(msg_g)
            self.get_logger().info("Gripper CERRADO (55%) en P1/P2 + offset")

        if idx == self.open_step:
            msg_g = Float32()
            msg_g.data = 0.0    # abrir
            self.grip_pub.publish(msg_g)
            self.get_logger().info("Gripper ABIERTO (0%) en P4 + offset")

        # Mandar la postura articular correspondiente
        q = self.q_traj[idx]
        pose = self.pose_traj[idx]

        if self.k < len(self.q_traj):
            self.k += 1

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.jnames
        msg.position = q.tolist()
        msg.velocity = [0.0] * len(self.jnames)
        msg.effort   = [0.0] * len(self.jnames)

        self.pub.publish(msg)

        self.marker.setPose(pose)
        self.marker.publish()


def main(args=None):
    rclpy.init(args=args)
    node = CartesianTrajNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


