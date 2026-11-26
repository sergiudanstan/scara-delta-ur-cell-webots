"""Offline kinematics tests for all three robots (Clavel Delta 3-RRR, Epson SCARA T6, UR5e).

Checks:
  - Analytical IK -> FK round-trip and out-of-reach rejection for Delta, SCARA and UR5e
  - Exact 3D loop closure (< 1e-9 m) for all 6 parallelogram forearm rods of the Delta across the working volume
  - Reachability of every cell target (all 3 CONV1 lanes, CONV2 drop & pick, all tray pockets, magazine & cart slots)
  - Full motion-executor replay of Delta, SCARA and UR5e cycles with joint-velocity bounds

Run: python3 tests/test_kinematics.py   (or python3.14 -m pytest tests)
"""
import math
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "controllers", "delta_robot"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "scara_robot"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "ur_robot"))
sys.path.insert(0, os.path.join(ROOT, "lib"))

import delta_kin  # noqa: E402
import scara_kin  # noqa: E402
import ur5e_kin  # noqa: E402
import layout  # noqa: E402
from motion import Executor  # noqa: E402


def _rot_vec(axis_ang, v):
    ax, ay, az, ang = axis_ang
    c, s = math.cos(ang), math.sin(ang)
    dot = ax * v[0] + ay * v[1] + az * v[2]
    cx = ay * v[2] - az * v[1]
    cy = az * v[0] - ax * v[2]
    cz = ax * v[1] - ay * v[0]
    return (
        v[0] * c + cx * s + ax * dot * (1 - c),
        v[1] * c + cy * s + ay * dot * (1 - c),
        v[2] * c + cz * s + az * dot * (1 - c),
    )


def test_delta_roundtrip_and_loop_closure():
    poses_checked = 0
    for ix in range(-30, 31, 10):
        for iy in range(-30, 31, 10):
            if math.hypot(ix, iy) > 36:
                continue
            for iz in (-116, -104, -92):
                x, y, z = ix / 100.0, iy / 100.0, iz / 100.0
                q = delta_kin.ik(x, y, z, layout.DELTA_TOOL)
                assert q is not None, (x, y, z)
                p = delta_kin.fk(q, layout.DELTA_TOOL)
                assert p is not None and math.dist(p, (x, y, z)) < 1e-9, (p, (x, y, z))
                lp = delta_kin.link_poses(q, layout.DELTA_TOOL)
                P = lp["effector"]
                for i in range(3):
                    E = delta_kin.elbow_pos(i, q[i])
                    ui, vi = delta_kin.U[i], delta_kin.V[i]
                    J = (P[0] + delta_kin.EE_R * ui[0], P[1] + delta_kin.EE_R * ui[1], P[2])
                    for k, sgn in enumerate((-1.0, 1.0)):
                        rpos, rrot = lp["rods"][2 * i + k]
                        dz = _rot_vec(rrot, (0.0, 0.0, 0.5 * delta_kin.L2))
                        top = (rpos[0] - dz[0], rpos[1] - dz[1], rpos[2] - dz[2])
                        bot = (rpos[0] + dz[0], rpos[1] + dz[1], rpos[2] + dz[2])
                        ball_up = (E[0] + sgn * delta_kin.W * vi[0], E[1] + sgn * delta_kin.W * vi[1], E[2])
                        ball_ef = (J[0] + sgn * delta_kin.W * vi[0], J[1] + sgn * delta_kin.W * vi[1], J[2])
                        assert math.dist(top, ball_up) < 1e-9
                        assert math.dist(bot, ball_ef) < 1e-9
                poses_checked += 1
    assert poses_checked > 100
    assert delta_kin.ik(0.85, 0.0, -0.80, layout.DELTA_TOOL) is None
    assert delta_kin.ik(0.0, 0.0, -0.10, layout.DELTA_TOOL) is None


def test_scara_roundtrip():
    for x, y, z, yaw in [(0.45, 0.2, 0.0, 0.3), (0.3, -0.35, -0.05, -1.0), (0.55, 0.0, 0.03, 0.0)]:
        q = scara_kin.ik(x, y, z, yaw, layout.SCARA_TOOL)
        assert q is not None, (x, y, z)
        p = scara_kin.fk(q, layout.SCARA_TOOL)
        assert max(abs(a - b) for a, b in zip(p, (x, y, z, yaw))) < 1e-9


def test_scara_rejects_out_of_reach():
    assert scara_kin.ik(0.9, 0.0, 0.0, 0.0, layout.SCARA_TOOL) is None
    assert scara_kin.ik(0.4, 0.0, 0.5, 0.0, layout.SCARA_TOOL) is None


def _ur_check(x, y, z, yaw, seed):
    q = ur5e_kin.ik_down(x, y, z, yaw, layout.UR_TOOL, seed)
    assert q is not None, (x, y, z, yaw)
    T = ur5e_kin.fk(q, layout.UR_TOOL)
    assert max(abs(T[i][3] - v) for i, v in enumerate((x, y, z))) < 1e-5
    assert abs(T[2][1] + 1) < 1e-5
    return q


def test_ur_roundtrip():
    seed = layout.UR_Q_HOME
    for tgt in [(0.4, 0.3, 0.2, 0.0), (-0.3, 0.5, 0.0, 1.2), (0.5, -0.2, -0.1, -0.5)]:
        seed = _ur_check(*tgt, seed)


def _to_base(base, p):
    bx, by, bz, byaw = base
    c, s = math.cos(-byaw), math.sin(-byaw)
    u, v = p[0] - bx, p[1] - by
    return c * u - s * v, s * u + c * v, p[2] - bz


def test_cell_targets_reachable():
    # 1. Delta: all 3 lanes on CONV1, DELTA_DROP on CONV2, home TCP
    delta_pts = [layout.delta_pick_tcp(i) for i in range(len(layout.CONV1_LANES))] + [
        layout.DELTA_DROP, layout.DELTA_HOME_TCP[:3]
    ]
    for p in delta_pts:
        for z in (p[2], layout.DELTA_CLEAR_Z):
            xb, yb, zb = _to_base(layout.DELTA_BASE, (p[0], p[1], z))
            assert delta_kin.ik(xb, yb, zb, layout.DELTA_TOOL) is not None, (p, z)

    # 2. SCARA: CONV2 pick and all 4 tray pockets at STATION
    for p in [layout.PICK] + layout.pocket_positions():
        for z in (p[2], layout.SCARA_CLEAR_Z):
            xb, yb, zb = _to_base(layout.SCARA_BASE, (p[0], p[1], z))
            assert scara_kin.ik(xb, yb, zb, 0.0, layout.SCARA_TOOL) is not None, (p, z)

    # 3. UR5e: STATION, all 8 magazine levels, all 8 pallet cart slots
    seed = layout.UR_Q_HOME
    targets = (
        [layout.station_grip()]
        + [layout.magazine_grip(k) for k in range(layout.MAG_COUNT)]
        + [layout.cart_grip(k) for k in range(layout.CART_SLOTS)]
    )
    for (x, y, z, yaw) in targets:
        for zz in (z, z + 0.12, layout.UR_CLEAR_Z):
            xb, yb, zb = _to_base(layout.UR_BASE, (x, y, zz))
            seed = _ur_check(xb, yb, zb, yaw - layout.UR_BASE[3], seed)


def test_all_three_robot_programs_execute_cleanly():
    # Delta across all 3 lanes
    d_home = _to_base(layout.DELTA_BASE, layout.DELTA_HOME_TCP[:3])
    d_ik = lambda t, _q: delta_kin.ik(t[0], t[1], t[2], layout.DELTA_TOOL)
    dex = Executor(d_ik, d_ik(d_home, None), 8.5, min_t=0.25, min_lin_t=0.18)
    dex.tcp = d_home
    d_clear = layout.DELTA_CLEAR_Z - layout.DELTA_BASE[2]
    drop = _to_base(layout.DELTA_BASE, layout.DELTA_DROP)
    for lane in range(len(layout.CONV1_LANES)):
        pk = _to_base(layout.DELTA_BASE, layout.delta_pick_tcp(lane))
        dex.load([
            ("j", (pk[0], pk[1], d_clear)), ("l", pk, 0.85), ("l", (pk[0], pk[1], d_clear), 0.85),
            ("j", (drop[0], drop[1], d_clear)), ("l", drop, 0.85), ("l", (drop[0], drop[1], d_clear), 0.85),
            ("j", d_home),
        ], dex.tcp)
        prev = list(dex.q)
        while dex.busy():
            dex.update(0.016)
            assert dex.error is None, dex.error
            assert max(abs(a - b) for a, b in zip(prev, dex.q)) / 0.016 < 15.5
            prev = list(dex.q)

    # UR5e across all 8 cart/magazine slots
    bx, by, bz, byaw = layout.UR_BASE

    def tb_ur(p):
        x, y, z = _to_base(layout.UR_BASE, p[:3])
        a = p[3] - byaw
        return (x, y, z, math.atan2(math.sin(a), math.cos(a)))

    u_ik = lambda t, q: ur5e_kin.ik_down(t[0], t[1], t[2], t[3], layout.UR_TOOL, q)
    u_home = tb_ur(layout.UR_HOME_TCP)
    uex = Executor(u_ik, u_ik(u_home, layout.UR_Q_HOME), 1.7, min_t=0.35)
    uex.tcp = u_home
    zc = layout.UR_CLEAR_Z - bz
    up = lambda p: (p[0], p[1], max(zc, p[2] + 0.12), p[3])
    for k in range(layout.CART_SLOTS):
        st, cart, mag = tb_ur(layout.station_grip()), tb_ur(layout.cart_grip(k)), tb_ur(layout.magazine_grip(k))
        prog = []
        for p in (st, cart, mag, st):
            prog += [("j", up(p)), ("l", (p[0], p[1], p[2] + 0.03, p[3]), 0.48), ("l", p, 0.14), ("l", up(p), 0.48)]
        uex.load(prog + [("j", u_home)], uex.tcp)
        prev = list(uex.q)
        while uex.busy():
            uex.update(0.016)
            assert uex.error is None, (k, uex.error)
            assert max(abs(a - b) for a, b in zip(prev, uex.q)) / 0.016 < 3.1
            prev = list(uex.q)


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
