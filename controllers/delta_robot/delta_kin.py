"""Forward / inverse kinematics and closed-loop rod poses for the 3-RRR Clavel Delta robot (Webots R2025a, Z-up).

Robot base frame (metres):
  Origin (0, 0, 0) lies on the motor-axis plane; +Z is up.
  Three arms sit at azimuths PHI = (90, 210, 330) deg:
    radial outward unit vector  u_i = (cos phi_i, sin phi_i, 0)
    motor axis unit vector      v_i = (-sin phi_i, cos phi_i, 0)   (u_i rotated +theta_i about v_i swings toward -Z)
  Motor shaft i at B_i = R * u_i, upper arm length L1, parallelogram forearm length L2, effector cross-shaft at
  J_i = P + r * u_i where P = (x, y, z + tool_len) is the effector plate centre.
  No external dependencies.
"""
import math

R = 0.200
EE_R = 0.060
L1 = 0.380
L2 = 0.900
W = 0.030                 # half-spacing between the two parallel carbon rods of each forearm
SPRING_OFFSET = 0.080     # distance of the tension springs from the upper and lower ball joints
PHI = tuple(math.radians(d) for d in (90.0, 210.0, 330.0))
U = tuple((math.cos(p), math.sin(p), 0.0) for p in PHI)
V = tuple((-math.sin(p), math.cos(p), 0.0) for p in PHI)
LIMITS = [(-0.45, 1.45), (-0.45, 1.45), (-0.45, 1.45)]


def _add(a, b, s=1.0):
    return (a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _unit(a):
    n = math.hypot(a[0], a[1], a[2])
    return (a[0] / n, a[1] / n, a[2] / n)


def _rot_from_cols(X, Y, Z):
    """Axis-angle [ax, ay, az, angle] for a 3x3 proper rotation whose columns are X, Y, Z."""
    m = [[X[0], Y[0], Z[0]], [X[1], Y[1], Z[1]], [X[2], Y[2], Z[2]]]
    c = max(-1.0, min(1.0, (m[0][0] + m[1][1] + m[2][2] - 1.0) / 2.0))
    ang = math.acos(c)
    if ang < 1e-6:
        return [0.0, 0.0, 1.0, 0.0]
    s = math.sin(ang)
    if s > 1e-4:
        return [(m[2][1] - m[1][2]) / (2 * s), (m[0][2] - m[2][0]) / (2 * s), (m[1][0] - m[0][1]) / (2 * s), ang]
    i = max(range(3), key=lambda k: m[k][k])
    ax = [0.0, 0.0, 0.0]
    ax[i] = math.sqrt(max(0.0, (m[i][i] + 1.0) / 2.0))
    for j in range(3):
        if j != i:
            ax[j] = (m[i][j] + m[j][i]) / (4.0 * ax[i])
    return ax + [ang]


def elbow_pos(i, theta):
    """Elbow cross-shaft centre E_i in the base frame for arm i at angle theta."""
    ui = U[i]
    c, s = math.cos(theta), math.sin(theta)
    return ((R + L1 * c) * ui[0], (R + L1 * c) * ui[1], -L1 * s)


def ik(x, y, z, tool_len):
    """TCP (x, y, z) in base frame -> [q0, q1, q2] (elbow-out branch), or None if out of workspace / limits."""
    P = (x, y, z + tool_len)
    out = []
    for i in range(3):
        ui, vi = U[i], V[i]
        D = (P[0] - (R - EE_R) * ui[0], P[1] - (R - EE_R) * ui[1], P[2])
        a = _dot(D, ui)
        b = D[2]
        c = _dot(D, vi)
        rho = math.hypot(a, b)
        if rho < 1e-9:
            return None
        k = (a * a + b * b + c * c + L1 * L1 - L2 * L2) / (2.0 * L1)
        if abs(k) > rho:
            return None
        th = math.atan2(-b, a) - math.acos(max(-1.0, min(1.0, k / rho)))
        lo, hi = LIMITS[i]
        if not (lo - 1e-9 <= th <= hi + 1e-9):
            return None
        out.append(min(max(th, lo), hi))
    return out


def fk(q, tool_len):
    """Joint angles [q0, q1, q2] -> TCP (x, y, z) in base frame via exact 3-sphere trilateration, or None."""
    C = []
    for i in range(3):
        ui = U[i]
        c, s = math.cos(q[i]), math.sin(q[i])
        C.append(((R - EE_R + L1 * c) * ui[0], (R - EE_R + L1 * c) * ui[1], -L1 * s))
    d10 = _sub(C[1], C[0])
    d = math.hypot(*d10)
    if d < 1e-9:
        return None
    ex = (d10[0] / d, d10[1] / d, d10[2] / d)
    d20 = _sub(C[2], C[0])
    ix = _dot(ex, d20)
    rem = _sub(d20, (ex[0] * ix, ex[1] * ix, ex[2] * ix))
    jy = math.hypot(*rem)
    if jy < 1e-9:
        return None
    ey = (rem[0] / jy, rem[1] / jy, rem[2] / jy)
    ez = _cross(ex, ey)
    if ez[2] > 0.0:
        ez = (-ez[0], -ez[1], -ez[2])   # pick the lower (-Z) intersection
    xp = 0.5 * d
    yp = (ix * ix + jy * jy) / (2.0 * jy) - (ix / jy) * xp
    z2 = L2 * L2 - xp * xp - yp * yp
    if z2 < 0.0:
        return None
    zp = math.sqrt(z2)
    P = (
        C[0][0] + xp * ex[0] + yp * ey[0] + zp * ez[0],
        C[0][1] + xp * ex[1] + yp * ey[1] + zp * ez[1],
        C[0][2] + xp * ex[2] + yp * ey[2] + zp * ez[2],
    )
    return (P[0], P[1], P[2] - tool_len)


def link_poses(q, tool_len):
    """Closed-loop poses (in base frame) for the effector, 6 forearm rods (local +Z along rod), and 6 springs."""
    tcp = fk(q, tool_len)
    if tcp is None:
        return None
    P = (tcp[0], tcp[1], tcp[2] + tool_len)
    rods = []
    springs = []
    for i in range(3):
        ui, vi = U[i], V[i]
        E = elbow_pos(i, q[i])
        J = _add(P, ui, EE_R)
        d = _unit(_sub(J, E))
        X_rod = _unit(_cross(vi, d))
        Y_rod = _cross(d, X_rod)
        rot_rod = _rot_from_cols(X_rod, Y_rod, d)
        for sgn in (-1.0, 1.0):
            base_ball = _add(E, vi, sgn * W)
            rods.append((_add(base_ball, d, 0.5 * L2), rot_rod))
        rot_spr = _rot_from_cols(ui, (0.0, 0.0, -1.0), vi)
        springs.append((_add(E, d, SPRING_OFFSET), rot_spr))
        springs.append((_add(J, d, -SPRING_OFFSET), rot_spr))
    return dict(tcp=tcp, effector=P, rods=rods, springs=springs)
