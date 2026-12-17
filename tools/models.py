"""NumPy ports of the three student models (robot_kr16.cpp, robot_turret.cpp,
robot_ur10.cpp), used for offline analysis. Each fk() returns the 4x4 pose of
the tool frame (tool0) in the base frame, exactly as the C++ fMe(q)."""
import numpy as np

HALF_PI = np.pi / 2


def rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.]])


def ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1.]])


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]])


def tr(x, y, z):
    m = np.eye(4)
    m[:3, 3] = (x, y, z)
    return m


def mdh(alpha, a, theta, r):
    return rx(alpha) @ tr(a, 0, 0) @ rz(theta) @ tr(0, 0, r)


# ---------------- KUKA KR16 (MDH, robot_kr16.cpp) ----------------
KR16_DIR = np.array([-1, 1, 1, -1, -1, -1.])
KR16_TABLE = [(0, 0, 0, 0.675), (-HALF_PI, 0.26, 0, 0), (0, 0.68, HALF_PI, 0),
              (HALF_PI, 0.035, 0, 0.67), (HALF_PI, 0, 0, 0), (-HALF_PI, 0, 0, 0)]


def kr16_frames(q):
    M = np.eye(4)
    out = []
    for i, (al, a, off, r) in enumerate(KR16_TABLE):
        M = M @ mdh(al, a, KR16_DIR[i] * q[i] + off, r)
        out.append(M)
    return out


def kr16_fk(q):
    return kr16_frames(q)[-1] @ tr(0, 0, 0.158)


# ---------------- Turret RRP (robot_turret.cpp) ----------------
def turret_fk(q):
    b = 0.5
    M = mdh(0, 0, q[0], b) @ mdh(HALF_PI, 0, q[1], 0) @ mdh(-HALF_PI, 0, 0, q[2])
    return M @ tr(0, 0, 0.1)


# ---------------- UR-10 (URDF chain, robot_ur10.cpp) ----------------
UR_XYZ = [(0, 0, 0.1273), (0, 0.220941, 0), (0, -0.1719, 0.612),
          (0, 0, 0.5723), (0, 0.1149, 0), (0, 0, 0.1157)]


def ur10_frames(q):
    M = np.eye(4)
    out = []
    for i in range(6):
        pitch = HALF_PI if i in (1, 3) else 0.0
        M = M @ tr(*UR_XYZ[i]) @ ry(pitch)
        M = M @ (rz(q[i]) if i in (0, 4) else ry(q[i]))
        out.append(M)
    return out


def ur10_fk(q):
    return ur10_frames(q)[-1] @ tr(0, 0.1922, 0) @ rx(-HALF_PI)


FK = {'kr16': kr16_fk, 'turret': turret_fk, 'ur10': ur10_fk}
DOF = {'kr16': 6, 'turret': 3, 'ur10': 6}


def jacobian(robot, q, eps=1e-7):
    """Geometric Jacobian of the tool point, base frame, by finite differences."""
    q = np.asarray(q, float)
    M = FK[robot](q)
    J = np.zeros((6, len(q)))
    for i in range(len(q)):
        dq = q.copy()
        dq[i] += eps
        Md = FK[robot](dq)
        J[:3, i] = (Md[:3, 3] - M[:3, 3]) / eps
        W = (Md[:3, :3] - M[:3, :3]) / eps @ M[:3, :3].T
        J[3:, i] = (W[2, 1], W[0, 2], W[1, 0])
    return J


def rot_err(R):
    """theta*u of a rotation matrix."""
    c = np.clip((np.trace(R) - 1) / 2, -1, 1)
    th = np.arccos(c)
    if th < 1e-9:
        return np.zeros(3)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if np.pi - th < 1e-6:
        w, V = np.linalg.eigh((R + R.T) / 2)
        return th * V[:, np.argmax(w)]
    return th * v / (2 * np.sin(th))


def quat_to_R(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
