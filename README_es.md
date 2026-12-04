# Brazo robótico de 4 GDL — ESP32-S3 + ROS 2

*[English version](README.md)*

<p align="center">
  <img src="docs/img/arm.jpg" height="300" alt="El brazo armado">
  &nbsp;
  <img src="docs/img/rviz.jpg" height="300" alt="El modelo URDF en RViz">
</p>

Brazo robótico serie de 4 grados de libertad con gripper:
- mecánica impresa en 3D, con reductores planetarios;
- motores paso a paso con encoders magnéticos absolutos;
- control por articulación en un **ESP32-S3**;
- una capa **ROS 2** en una Raspberry Pi que resuelve la cinemática y ejecuta trayectorias cartesianas de pick and
  place.

Desarrollado para el curso *Fundamentos de Robótica* de la UTEC (Lima, Perú).

**Lo que hice:** el diseño mecánico del brazo en Fusion 360 (los reductores planetarios están adaptados de un diseño
existente, ver [Créditos](#créditos)), la impresión 3D y el ensamblaje, la electrónica, el firmware del ESP32-S3, el
puente con ROS 2, la cinemática y el nodo de trayectorias.

<p align="center"><img src="docs/img/fair_2025.jpg" width="85%" alt="El brazo en la feria de proyectos de la UTEC, con su modelo URDF en RViz"></p>
<p align="center"><sub>En la feria de proyectos de la UTEC (diciembre de 2025), donde obtuvo el tercer puesto. A la derecha, el modelo URDF en RViz.</sub></p>

## Lo principal

- **Mecánica:** 4 articulaciones de revolución (giro de la base, hombro, codo y giro de la muñeca) más un gripper con
  servo, y un reductor planetario impreso entre cada motor y su articulación. Eslabones de 223, 305 y 244 mm, con un alcance
  de ≈ 0,55 m.
- **Actuadores y sensores:** 4 motores NEMA 17 con drivers STEP/DIR y 4 encoders magnéticos absolutos de 12 bits. Los
  lee un PSoC, que se los manda al ESP32-S3 por UART.
- **Firmware (ESP32-S3):**
  - lazo de posición por articulación;
  - conteo de vueltas de los encoders por software;
  - pulsos de paso con el periférico LEDC;
  - estado guardado en la NVS;
  - protocolo serie de texto con el host.
- **ROS 2 (Raspberry Pi):**
  - un nodo puente que traduce `sensor_msgs/JointState` al protocolo serie y de vuelta;
  - cinemática directa con Denavit–Hartenberg;
  - cinemática inversa: analítica, y además por Newton y por gradiente con un jacobiano numérico;
  - un nodo que convierte puntos cartesianos en una trayectoria articular a 50 Hz, con eventos del gripper (pick
    and place).
- **URDF / xacro** exportado del CAD, para RViz, con un lanzador de Gazebo Classic.

## Arquitectura

<p align="center"><img src="docs/img/block_diagram.jpg" width="85%" alt="Diagrama de bloques"></p>

| Enlace | Sentido | Mensaje |
|---|---|---|
| ROS 2 → ESP32 | objetivos articulares | `CMD:base_limb01=<rad>;limb01_limb02=<rad>;limb02_limb03=<rad>;limb03_limb04=<rad>` |
| ROS 2 → ESP32 | gripper | `GRIP:<0..100>` |
| ESP32 → ROS 2 | realimentación (≤ 50 Hz) | `FB:base_limb01=<rad>;...` |
| PSoC → ESP32 | encoders en crudo | `<r0,r1,r2,r3>` (0–4095 cada uno) |

Los nombres de las articulaciones son los mismos en el URDF, el firmware y los mensajes de ROS 2: la realimentación
llega directo a `robot_state_publisher` y a RViz.

<p align="center">
  <img src="docs/img/electronics.jpg" width="60%" alt="Electrónica">
  &nbsp;
  <img src="docs/img/dh_frames.jpg" width="25%" alt="Marcos DH sobre el CAD">
</p>
<p align="center"><sub>Electrónica (sensores, controladores, alimentación y actuadores) y los marcos DH sobre el modelo CAD.</sub></p>

## Estructura del repositorio

```
firmware/
  esp32_demo/          firmware final (gripper y estado en la NVS), el de la demostración
  esp32_bridge/        puente serie y lazo de control mínimos, sin gripper
  bringup/             pruebas de un solo subsistema (encoder, tramas del PSoC, un motor, protocolo simulado)
  legacy/              versiones anteriores, para ver cómo evolucionaron las ganancias
ros2_ws/src/
  esp32_bridge/        nodo puente + fkine/ (cinemática, trayectorias y pruebas)
  final_urdf_description/   URDF/xacro, mallas y lanzadores de RViz y Gazebo
cad/
  step/  fusion/  stl/ fuentes STEP y de Fusion 360, y los STL imprimibles del gripper y la base
docs/img/              fotos y diagramas
```

## Cómo usarlo

**Firmware** (core Arduino-ESP32 3.x; la librería `ESP32Servo` para `esp32_demo`):

```bash
arduino-cli core install esp32:esp32
arduino-cli lib install ESP32Servo
arduino-cli compile --fqbn esp32:esp32:esp32s3 firmware/esp32_demo
arduino-cli upload  --fqbn esp32:esp32:esp32s3 -p /dev/ttyACM0 firmware/esp32_demo
```

Se puede manejar sin ROS desde cualquier monitor serie a 115200 baudios, por ejemplo con
`CMD:base_limb01=0.5;limb01_limb02=-0.2` o `GRIP:30`.

**ROS 2** (desarrollado en Ubuntu 24.04 con ROS 2 Jazzy en una Raspberry Pi):

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install && source install/setup.bash

ros2 launch final_urdf_description display.launch.py          # el modelo en RViz, con deslizadores
ros2 run esp32_bridge esp32_bridge_node --ros-args -p port:=/dev/ttyACM0
cd src/esp32_bridge/fkine && python3 trayectory.py              # trayectoria de pick and place
```

`fkine/command.py` manda una postura articular y muestra el marco del efector final en RViz.
`fkine/test_fkine.py` prueba la cinemática directa.

## Cinemática

- **Directa:** convención DH estándar (`fkine_brazo` en `fkine/lab4functions.py`).
- **Inversa** (`ikine3`): el ángulo de la base sale de `atan2(y, x)`, y el hombro y el codo del problema plano de 2
  eslabones con la ley de cosenos, considerando el desfase del hombro. `ikine` (Newton) e `ik_gradient` resuelven lo
  mismo de forma numérica con un jacobiano por diferencias finitas.
- **Trayectorias** (`trayectory.py`):
  - tramos rectos en el espacio cartesiano entre puntos de paso;
  - cada punto se resuelve con la cinemática inversa, partiendo de la solución anterior;
  - se publica a 50 Hz, con tiempos de espera y eventos de apertura y cierre del gripper.

## Estado y limitaciones

El brazo llega a las posiciones pedidas con la cinemática inversa, y el nodo de trayectorias de pick and place está
incluido. Es un prototipo de curso, así que:
- **Control:** el lazo de cada articulación es proporcional con banda muerta y velocidades mínima y máxima fijas. En la
  práctica se mueve a velocidad constante, sin un perfil suave.
- **Homing:** no hay. El cero es la postura al encender; el firmware de la demostración guarda la posición en la NVS
  entre reinicios.
- **Seguridad:** el firmware no tiene vigilancia de la comunicación, límites articulares por software ni control del
  habilitador de los drivers.
- **Simulación:** la configuración de RViz se copió de otro proyecto, y las inercias exportadas del CAD no están
  ajustadas para Gazebo. `gazebo.launch.py` viene del exportador del CAD y es para Gazebo Classic (ROS 2 Humble o
  anterior).

## Créditos

Los reductores planetarios impresos están basados en un diseño publicado en YouTube, que modifiqué para este brazo.
Ese diseño es de su autor original y no lo cubre la licencia de este repositorio.

## Licencia

[MIT](LICENSE) © 2026 Manuel Salazar, salvo el diseño original del reductor (ver [Créditos](#créditos)).
