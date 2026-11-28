#!/usr/bin/env python3
import numpy as np
from numpy import sqrt, cos, sin, pi
from numpy import arctan2 as atan2

from copy import copy

# ---------------------------
#  Matriz DH clásica
# ---------------------------
def dh(a, alpha, d, theta):
    """
    Devuelve la matriz de transformación homogénea A_i usando
    los parámetros DH: a, alpha, d, theta (en radianes).
    """
    ca = np.cos(alpha)
    sa = np.sin(alpha)
    ct = np.cos(theta)
    st = np.sin(theta)

    A = np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,      ca,     d],
        [0.0,     0.0,     0.0,   1.0]
    ])
    return A


# ---------------------------
#  FK de TU brazo 4GDL
# ---------------------------
def fkine_brazo(q):
    """
    Cinemática directa de TU brazo de 4 GDL.

    Parámetros
    ----------
    q : array-like de longitud 4
        [q1, q2, q3, q4] en radianes.

    Devuelve
    --------
    T : ndarray 4x4
        Matriz de transformación homogénea del efector final
        respecto al frame base.
    """

    # Desempaquetar los 4 ángulos articulares
    q1, q2, q3, q4 = q
    
    L1=222.739/1000
    L2=51.70/1000
    L3=304.701/1000
    L4=243.832/1000

   
    a1, alpha1, d1, offset1 = 0, np.pi/2, L1, np.pi/2
    a2, alpha2, d2, offset2 = L4, 0, 0, np.pi/2
    a3, alpha3, d3, offset3 = 0, np.pi/2, -L2, np.pi/2
    a4, alpha4, d4, offset4 = 0, 0, L3, 0
    
    A1 = dh(a1, alpha1, d1, q1 + offset1)
    A2 = dh(a2, alpha2, d2, q2 + offset2)
    A3 = dh(a3, alpha3, d3, q3 + offset3)
    A4 = dh(a4, alpha4, d4, q4 + offset4)

    T = A1 @ A2 @ A3 @ A4 #np.array([[-1,0,0,0],[0,-1,0,0],[0,0,1,0],[0,0,0,1]])

    return T

def rot2quat(R):
  """
  Convertir una matriz de rotacion en un cuaternion

  Entrada:
   R -- Matriz de rotacion
  Salida:
   Q -- Cuaternion [ew, ex, ey, ez]

  """
  dEpsilon = 1e-6
  quat = 4*[0.,]

  quat[0] = 0.5*np.sqrt(R[0,0]+R[1,1]+R[2,2]+1.0)
  if ( np.fabs(R[0,0]-R[1,1]-R[2,2]+1.0) < dEpsilon ):
    quat[1] = 0.0
  else:
    quat[1] = 0.5*np.sign(R[2,1]-R[1,2])*np.sqrt(R[0,0]-R[1,1]-R[2,2]+1.0)
  if ( np.fabs(R[1,1]-R[2,2]-R[0,0]+1.0) < dEpsilon ):
    quat[2] = 0.0
  else:
    quat[2] = 0.5*np.sign(R[0,2]-R[2,0])*np.sqrt(R[1,1]-R[2,2]-R[0,0]+1.0)
  if ( np.fabs(R[2,2]-R[0,0]-R[1,1]+1.0) < dEpsilon ):
    quat[3] = 0.0
  else:
    quat[3] = 0.5*np.sign(R[1,0]-R[0,1])*np.sqrt(R[2,2]-R[0,0]-R[1,1]+1.0)

  return np.array(quat)


def TF2xyzquat(T):
  """
  Convert a homogeneous transformation matrix into the a vector containing the
  pose of the robot.
  
  Input:
   T -- A homogeneous transformation
  Output:
   X -- A pose vector in the format [x y z ew ex ey ez], donde la first part
        is Cartesian coordinates and the last part is a quaternion
  """
  quat = rot2quat(T[0:3,0:3])
  res = [T[0,3], T[1,3], T[2,3], quat[0], quat[1], quat[2], quat[3]]
  return np.array(res)
  
# ---------------------------
#  Cinematica Inversa
# ---------------------------

def jacobian_position(q, delta=1e-4):
    """
    Calcula el Jacobiano numérico para la posición del efector final del robot.
    Entrada:
        q     -- vector de configuración articular [q1, q2, ..., qn]
        delta -- incremento pequeño para diferencias finitas (rad)
    Salida:
        J     -- matriz Jacobiana de 3 x n (solo posición)
    """
    q = np.array(q, dtype=float)
    n = len(q)
    J = np.zeros((3, n))

    # Transformación actual
    T = fkine_brazo(q)
    x = T[0:3, 3]  # posición actual (3x1)

    for i in range(n):
        dq = q.copy()
        dq[i] += delta  # incrementamos q_i

        T_delta = fkine_brazo(dq)
        x_delta = T_delta[0:3, 3]

        # Diferencia finita (derivada parcial)
        J[:, i] = (x_delta - x) / delta

    return J


# ---------------------------
#  Cinemática inversa (Newton)
# ---------------------------
def ikine(xdes, q0=None, epsilon=1e-3, max_iter=1000, delta=1e-4):
    """
    Calcular la cinemática inversa de un brazo robótico numéricamente a partir
    de la posición deseada xdes. Emplea el método de Newton.

    Entradas:
      xdes    -- vector 3x1 con la posición deseada [xd, yd, zd]
      q0      -- configuración articular inicial (vector de 4 elementos)
      epsilon -- tolerancia sobre ||e||
      max_iter-- máximo número de iteraciones
      delta   -- incremento para el Jacobiano numérico

    Salida:
      q       -- configuración articular encontrada (4x1)
    """
    xdes = np.array(xdes, dtype=float).flatten()

    if q0 is None:
        q = np.zeros(4, dtype=float)
    else:
        q = np.array(q0, dtype=float).copy()

    for i in range(max_iter):
        # Cinemática directa
        T = fkine_brazo(q)
        x = T[0:3, 3].flatten()  # posición actual

        # Error en posición
        e = xdes - x

        # Criterio de parada
        if np.linalg.norm(e) < epsilon:
            print(f"ikine: convergió en {i} iteraciones, error = {np.linalg.norm(e):.5f}")
            return q

        # Jacobiano de posición y paso de Newton
        J = jacobian_position(q, delta)
        dq = np.linalg.pinv(J) @ e

        q = q + dq

    # Si llega aquí, no convergió
    print(f"ikine: no convergió en {max_iter} iteraciones, error final = {np.linalg.norm(e):.5f}")
    return q


# ---------------------------
#  Cinemática inversa (método del gradiente)
# ---------------------------
def ik_gradient(xdes, q0=None, epsilon=1e-3, max_iter=1000, delta=1e-4, alpha=0.5):
    """
    Calcular la cinemática inversa numéricamente usando el método del gradiente.

    Entradas:
      xdes    -- vector 3x1 con la posición deseada [xd, yd, zd]
      q0      -- configuración articular inicial (vector de 4 elementos)
      epsilon -- tolerancia sobre ||e||
      max_iter-- máximo número de iteraciones
      delta   -- incremento para el Jacobiano numérico
      alpha   -- factor de aprendizaje (ganancia de gradiente)

    Salida:
      q       -- configuración articular encontrada (4x1)
    """
    xdes = np.array(xdes, dtype=float).flatten()

    if q0 is None:
        q = np.zeros(4, dtype=float)
    else:
        q = np.array(q0, dtype=float).copy()

    for i in range(max_iter):
        # Cinemática directa
        T = fkine_brazo(q)
        x = T[0:3, 3].flatten()

        # Error
        e = xdes - x

        if np.linalg.norm(e) < epsilon:
            print(f"ik_gradient: convergió en {i} iteraciones, error = {np.linalg.norm(e):.5f}")
            return q

        # Jacobiano y paso de gradiente
        J = jacobian_position(q, delta)
        q = q + alpha * (J.T @ e)

    print(f"ik_gradient: no convergió en {max_iter} iteraciones, error final = {np.linalg.norm(e):.5f}")
    return q


def ikine2(xdes, q0 = np.array([0., 0., 0., 0.])):

    L1=222.739/1000
    L2=51.70/1000
    L3=304.701/1000
    L4=243.832/1000

    x = xdes[0]
    y = xdes[1]
    z = xdes[2]
    
    q = np.array([0., 0., 0., 0.])
    qf = np.copy(q0)

    dmin = 1000.
    flag = False

    S1 = np.array([1.,1.,-1.,-1.])
    S2 = np.array([1.,-1.,1.,-1.])

    h = sqrt(x**2 + y**2)
    alpha = atan2(y, x)
    beta = np.arcsin(L2 / h)

    for i in range(4):
        #i=0
        print()
        q[0] = alpha + S1[i] * (beta + pi/2)   # bif 1
        
        if q[0] > pi:
            q[0] -= 2*pi
        if q[0] < -pi:
            q[0] += 2*pi
        print(q[0])

        hb = h*cos(beta)
        g = z - L1
        c3 = (L3**2 + L4**2 - hb**2 - g**2) / (2 * L3 *L4)
        s3 = S2[i] * sqrt(1 - c3**2)       # bif 2
        q[2] = atan2(s3, c3)*S1[i]
        print(q[2])

        if abs(q[2]) > 2*pi/3:
            continue
        
        s3 = sin(q[2])
        c3 = cos(q[2])
        gamma = atan2(g, hb)
        phi = atan2(L3*s3, L4+L3*c3)
        q[1] = (gamma - phi)     # confirmar
        print(q[1])

        if abs(q[1]) > pi/2:
            continue
        
        T_ref = fkine_brazo(qf)
        xdes = T_ref[0:3, 3]
        print(xdes)
        
        dis = np.linalg.norm(q - q0)
        if dis < dmin:
            dmin = dis
            qf = np.copy(q)
            flag = True
    
    if flag:
        print("solución encontrada: ", qf)
    else:
        print("no hay solución :(")
    
    return qf


def ikine3(xdes, q0=np.array([0., 0., 0., 0.])):

    L1 = 222.739 / 1000
    L2 = 51.70 / 1000
    L3 = 304.701 / 1000
    L4 = 243.832 / 1000

    x, y, z = xdes

    # h0 = proyección horizontal al eje Z
    h0 = np.sqrt(x ** 2 + y ** 2)
    alpha = np.arctan2(y, x)

    # Seguridad: el brazo tiene un offset L2 en horizontal
    if h0 < L2:
        print("Punto demasiado cerca del eje, no hay solución geométrica (h0 < L2).")
        return q0

    beta = np.arcsin(L2 / h0)

    S1 = np.array([1., 1., -1., -1.])  # hombro izquierda/derecha
    S2 = np.array([1., -1., 1., -1.])  # codo arriba/abajo

    soluciones = []
    dists = []

    for i in range(4):

        q = np.zeros(4)

        # -------------------
        # 1) q1 (joint base)
        # -------------------
        q[0] = alpha + S1[i] * (beta + np.pi / 2.0)

        # Normalizar a [-pi, pi]
        q[0] = np.arctan2(np.sin(q[0]), np.cos(q[0]))
        #print(f"q1({i}) = {q[0]:.3f}")

        # -------------------
        # 2) Plano RR (q2, q3)
        # -------------------
        h = h0 * np.cos(beta)
        g = z - L1

        r2 = h ** 2 + g ** 2  # distancia al punto en el plano

        # cos y sin de q3 por ley de cosenos
        c3 = (r2 - L3 ** 2 - L4 ** 2) / (2.0 * L3 * L4)
        if c3 < -1.0 or c3 > 1.0:
            print(f"  config {i}: |cos(q3)|>1, no real")
            continue

        s3 = S2[i] * np.sqrt(max(0.0, 1.0 - c3 ** 2))
        q[2] = np.arctan2(s3, c3)
        #print(f"q3({i}) = {q[2]:.3f}")

        # (opcional) limitar rango de q3
        if abs(q[2]) > 2*np.pi/3:
            continue

        # q2 con fórmula estándar de 2R
        s3 = sin(S1[i] * -q[2])
        c3 = cos(S1[i] * -q[2])

        gamma = np.arctan2(g, h)
        phi = np.arctan2(L3 * s3, L4 + L3 * c3)
        q[1] = pi/2 - (gamma - phi)
        #print(f"q2({i}) = {q[1]:.3f}")

        # (opcional) limitar rango de q2
        if abs(q[1]) > np.pi/2:
            continue

        # -------------------
        # 3) q4 de momento lo copiamos de q0
        # -------------------
        q[3] = q0[3]

        # Guardar solución y distancia a q0
        soluciones.append(q)
        dists.append(np.linalg.norm(q - q0))

    if not soluciones:
        print("no hay solución :(")
        return q0

    # Elegir la solución más cercana a q0
    idx = int(np.argmin(dists))
    qf = soluciones[idx]
    #print("solución encontrada:", qf)

    return qf

def traj(q0,XD):

    # 1. Posición deseada del efector final
    #XD = np.array([xd, yd, zd])

    # 2. Adivina inicial
    #q0 = ikine3(X0)

    # 3. IK
    q_sol = ikine3(XD, q0)
    #q_sol = (q_sol + np.pi) % (2*np.pi) - np.pi

    print("Solución de q (rad):", q_sol)
    print("Solución de q (deg):", q_sol * 180/np.pi)

    # 4. Verificar
    T_sol = fkine(q_sol)
    X_sol = T_sol[0:3, 3]
    print("Posición alcanzada:", X_sol)

    # ===== Trayectorias articulares =====
    t0 = 2.0
    tf = 4.0
    q_start = np.array([0.0, -pi/4,  pi/2, 0.0])
    q_final = q_sol

    # vector de tiempos (1 a 5 s, 400 puntos → dt ≈ 0.01 s)
    t = np.linspace(1.0, 5.0, 400)
    dt = t[1] - t[0]

    Q_traj = []
    for i in range(4):
        coeffs = quintic_coeffs(t0, tf, q_start[i], q_final[i])
        q_t, dq_t, ddq_t = quintic_traj(t, coeffs)
        Q_traj.append(q_t)

    Q_traj = np.array(Q_traj)  # shape = (4, 400)

    # Convertir a grados (ESP32 trabaja en grados)
    Q_deg = Q_traj * 180.0 / np.pi

    # ========== ENVIAR AL ESP32 POR SERIAL ==========
    # Cambia el puerto según tu PC:
    # - Windows: "COM3", "COM4", etc.
    # - Linux: "/dev/ttyUSB0" o "/dev/ttyACM0"
    # - Mac:   "/dev/tty.usbserial-XXXX"
    ser = serial.Serial("COM5", 115200, timeout=0.1)  # <-- CAMBIA ESTO

    # pequeño delay para que el ESP32 reinicie y esté listo
    time.sleep(2.0)

    print("\nEnviando trayectoria al robot...\n")

    t_start = time.time()

    for k in range(Q_deg.shape[1]):
        q1 = Q_deg[0, k]
        q2 = Q_deg[1, k]
        q3 = Q_deg[2, k]
        q4 = Q_deg[3, k]

        line = f"{q1:.3f} {q2:.3f} {q3:.3f} {q4:.3f}\n"
        ser.write(line.encode("utf-8"))
        # print("TX:", line.strip())   # debug si quieres

        # sincronizar al dt de la trayectoria
        t_target = t_start + (k+1)*dt
        while time.time() < t_target:
            pass  # busy-wait simple (puedes cambiar por time.sleep pequeñito)

    print("Trayectoria enviada.")
    ser.close()
