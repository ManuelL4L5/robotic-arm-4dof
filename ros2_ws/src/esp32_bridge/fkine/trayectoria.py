import numpy as np
from numpy import cos, sin, pi, sqrt
import time
import serial
import matplotlib.pyplot as plt

# ======= tus funciones de antes (quintic, fkine, newton, etc.) =======
# (copias aquí TODO tu código tal cual, no lo repito para no alargar)
# ==========================
# Trayectoria quíntica
# ==========================
def quintic_coeffs(t0, tf, q0, qf, dq0=0.0, dqf=0.0, ddq0=0.0, ddqf=0.0):
    """Devuelve [a5, a4, a3, a2, a1, a0] para una trayectoria quíntica."""
    A = np.array([
        [t0**5,      t0**4,      t0**3,     t0**2,   t0, 1],
        [tf**5,      tf**4,      tf**3,     tf**2,   tf, 1],
        [5*t0**4,    4*t0**3,    3*t0**2,   2*t0,    1,  0],
        [5*tf**4,    4*tf**3,    3*tf**2,   2*tf,    1,  0],
        [20*t0**3,   12*t0**2,   6*t0,      2,       0,  0],
        [20*tf**3,   12*tf**2,   6*tf,      2,       0,  0],
    ], dtype=float)

    b = np.array([q0, qf, dq0, dqf, ddq0, ddqf], dtype=float)
    return np.linalg.solve(A, b)   # [a5, a4, a3, a2, a1, a0]


def quintic_traj(t, coeffs):
    a5, a4, a3, a2, a1, a0 = coeffs
    q  = a5*t**5 + a4*t**4 + a3*t**3 + a2*t**2 + a1*t + a0
    dq = 5*a5*t**4 + 4*a4*t**3 + 3*a3*t**2 + 2*a2*t + a1
    ddq = 20*a5*t**3 + 12*a4*t**2 + 6*a3*t + 2*a2
    return q, dq, ddq

# ==========================
# Utilidades de rotación
# ==========================
def iasym(M):
    x = M[2, 1]
    y = M[0, 2]
    z = M[1, 0]
    return np.array([x, y, z])


def R2Q(R):
    Q = np.zeros(4)
    Q[0] = sqrt(1 + np.trace(R)) / 2.0
    Q[1:4] = iasym(R - R.T) / (4.0 * Q[0])
    return Q


def T2XQ(T):
    X = T[0:3, 3]
    R = T[0:3, 0:3]
    Q = R2Q(R)
    return np.concatenate((X, Q))

# ==========================
# Cinemática directa
# ==========================
def dh(d, theta, a, alpha):
    sth = sin(theta)
    cth = cos(theta)
    sa  = sin(alpha)
    ca  = cos(alpha)
    T = np.array([
        [cth, -ca*sth,  sa*sth, a*cth],
        [sth,  ca*cth, -sa*cth, a*sth],
        [0.0,      sa,      ca,     d],
        [0.0,     0.0,     0.0,   1.0]
    ])
    return T


def fkine(q):
    L1 = 0.25146
    L2 = 0.079
    L3 = 0.2468
    L4 = 0.154201
    L5 = 0.2244

    T1 = dh(L1, q[0] + pi/2, 0,   pi/2)
    T2 = dh(L2, q[1] + pi/2, L3,  pi)
    T3 = dh(L4, q[2] + pi/2, 0,   pi/2)
    T4 = dh(L5, q[3] + pi/2, 0,   0)

    T = T1 @ T2 @ T3 @ T4
    return T

# ==========================
# Jacobianos
# ==========================
def jacobian(q, delta=0.001):
    J = np.zeros((3, 4))
    for i in range(4):
        dq = q.copy()
        dq[i] += delta

        T  = fkine(q)
        dT = fkine(dq)

        X  = T[0:3, 3]
        dX = dT[0:3, 3]
        J[:, i] = (dX - X) / delta
    return J


def jacobian2(q, delta=0.001):
    J = np.zeros((7, 4))
    for i in range(4):
        dq = q.copy()
        dq[i] += delta

        T  = fkine(q)
        dT = fkine(dq)

        XQ  = T2XQ(T)
        dXQ = T2XQ(dT)

        J[:, i] = (dXQ - XQ) / delta
    return J

# ==========================
# IK por Newton
# ==========================
def newton(Xd, q0, epsilon=0.001, N=1000, delta=0.001):
    q = np.copy(q0)
    for _ in range(N):
        T = fkine(q)
        X = T[0:3, 3]
        err = Xd - X

        if np.linalg.norm(err) <= epsilon:
            break

        J = jacobian(q, delta)
        q += np.linalg.pinv(J) @ err
    return q


def newton2(XQd, q0, epsilon=0.001, N=1000, delta=0.001):
    q = np.copy(q0)
    for _ in range(N):
        T = fkine(q)
        XQ = T2XQ(T)
        err = XQd - XQ

        if np.linalg.norm(err) <= epsilon:
            break

        J = jacobian2(q, delta)
        q += np.linalg.pinv(J) @ err
    return q
# ... pegá acá tus definiciones de:
# quintic_coeffs, quintic_traj, iasym, R2Q, T2XQ,
# dh, fkine, jacobian, jacobian2, newton, newton2
# ================================================================

if __name__ == "__main__":
    # 1. Posición deseada del efector final
    xd = 0.2
    yd = 0.0
    zd = 0.3
    Xd = np.array([xd, yd, zd])

    # 2. Adivina inicial
    q0 = np.array([0.0, -pi/4,  pi/2, 0.0])

    # 3. IK
    q_sol = newton(Xd, q0)
    q_sol = (q_sol + np.pi) % (2*np.pi) - np.pi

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
