#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from sensor_msgs.msg import JointState
import serial
import time


class ESP32Bridge(Node):
    def __init__(self):
        super().__init__('esp32_bridge')

        # Parámetros ROS para no hardcodear todo
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)

        port = self.get_parameter('port').get_parameter_value().string_value
        baud = self.get_parameter('baudrate').get_parameter_value().integer_value

        # Nombres de juntas EXACTOS como en tu URDF
        self.joint_names = [
            'base_limb01',
            'limb01_limb02',
            'limb02_limb03',
            'limb03_limb04'
        ]

        # Abrir puerto serie
        try:
            self.ser = serial.Serial(port, baudrate=baud, timeout=0.01)
            self.get_logger().info(f'Abierto serial en {port} @ {baud} baud')
        except serial.SerialException as e:
            self.get_logger().error(f'No se pudo abrir {port}: {e}')
            raise SystemExit

        # Publisher de joint_states (salida hacia RViz)
        self.pub_js = self.create_publisher(JointState, 'joint_states', 10)

        # Subscriber de comandos de junta (entrada desde ROS)
        self.sub_cmd = self.create_subscription(
            JointState,
            'joint_commands',
            self.cmd_callback,
            10
        )

        # === NUEVO: subscriber para el gripper (0–100 %) ===
        self.sub_grip = self.create_subscription(
            Float32,
            'gripper_percent',
            self.gripper_callback,
            10
        )

        # Timer para leer continuamente desde el ESP32
        self.timer = self.create_timer(0.01, self.read_serial)  # 100 Hz

        # Buffer por si quieres hacer algo más adelante
        self._buffer = ""

    # ======================================================
    # Lectura de feedback: líneas "FB:base_limb01=...;..."
    # ======================================================
    def read_serial(self):
        """
        Lee todas las líneas disponibles desde el puerto serie
        y procesa las que empiezan con 'FB:'.
        """
        try:
            while self.ser.in_waiting > 0:
                line_bytes = self.ser.readline()
                if not line_bytes:
                    break

                try:
                    line = line_bytes.decode('utf-8').strip()
                except UnicodeDecodeError:
                    continue

                if not line:
                    continue

                # Debug opcional:
                # self.get_logger().info(f"RX: {line}")

                if line.startswith('FB:'):
                    self.handle_feedback_line(line)
                # todo lo demás se ignora (mensajes de debug del ESP32)
        except serial.SerialException as e:
            self.get_logger().error(f'Error de serial: {e}')

    def handle_feedback_line(self, line: str):
        """
        Parsea una línea tipo:
        FB:base_limb01=0.1234;limb01_limb02=...;...
        y la publica en /joint_states
        """
        payload = line[3:]  # quitar "FB:"
        data = {}

        for token in payload.split(';'):
            token = token.strip()
            if not token:
                continue
            if '=' not in token:
                continue
            name, val = token.split('=', 1)
            name = name.strip()
            try:
                value = float(val)
            except ValueError:
                continue
            data[name] = value  # valor en radianes

        # Construir JointState
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.joint_names)
        msg.position = [data.get(jn, 0.0) for jn in self.joint_names]

        self.pub_js.publish(msg)
        # Debug opcional:
        # self.get_logger().info(f'Publicado joint_states: {msg.position}')

    # ======================================================
    # Envío de comandos: /joint_commands -> "CMD:... \n"
    # ======================================================
    def cmd_callback(self, msg: JointState):
        """
        Convierte JointState en línea:
        CMD:base_limb01=...;limb01_limb02=...;... \n
        con los ángulos en radianes (coincidiendo con el ESP32)
        """
        # Crear diccionario nombre->posición
        data = dict(zip(msg.name, msg.position))

        # Asegurar orden y nombres correctos
        parts = []
        for jn in self.joint_names:
            val = data.get(jn, 0.0)
            parts.append(f'{jn}={val:.4f}')   # rad

        line = 'CMD:' + ';'.join(parts) + '\n'

        try:
            self.ser.write(line.encode('utf-8'))
            self.ser.flush()
            # Debug opcional:
            self.get_logger().info(f'TX: {line.strip()}')
        except serial.SerialException as e:
            self.get_logger().error(f'Error escribiendo en serial: {e}')

    # ======================================================
    # NUEVO: envío de comando GRIP:xx\n al ESP32
    # ======================================================
    def gripper_callback(self, msg: Float32):
        """
        Recibe un porcentaje 0–100 en /gripper_percent
        y manda 'GRIP:xx\\n' por serial al ESP32.
        """
        pct = max(0.0, min(100.0, msg.data))  # saturar
        pct_int = int(pct)                    # entero 0–100

        line = f'GRIP:{pct_int}\n'
        try:
            self.ser.write(line.encode('utf-8'))
            self.ser.flush()
            self.get_logger().info(f'TX GRIP: {pct_int}%')
        except serial.SerialException as e:
            self.get_logger().error(f'Error escribiendo GRIP en serial: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = ESP32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

