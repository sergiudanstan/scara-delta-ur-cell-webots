#!/usr/bin/env python3
"""Renders docs/*.jpg and docs/cycle.gif from recorded 3D poses of the running PLC + 3-robot simulation.

When Webots GUI rendering is available outside a proxy-restricted shell, `tools/build_media.sh` can also be used
to render native Webots PBR screenshots and MP4 movies directly from `worlds/scara_delta_ur_cell.wbt`.
"""
import math
import os
import runpy
import sys
import threading
import types

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl-scara-delta-ur")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from PIL import Image

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "lib"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "delta_robot"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "scara_robot"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "ur_robot"))
sys.path.insert(0, os.path.join(ROOT, "tests"))

import layout as L  # noqa: E402
import delta_kin as DK  # noqa: E402
import scara_kin as SK  # noqa: E402
import ur5e_kin as UK  # noqa: E402
import test_cell_simulation as TCS  # noqa: E402


def ur_joint_positions(q):
    """World positions of the UR5e shoulder, elbow, wrists, and TCP."""
    bx, by, bz, byaw = L.UR_BASE
    cb, sb = math.cos(byaw), math.sin(byaw)

    def to_w(T):
        x, y, z = T[0][3], T[1][3], T[2][3]
        return (bx + cb * x - sb * y, by + sb * x + cb * y, bz + z)

    pts = [(bx, by, bz)]
    T = UK._m(UK._t(0, 0, 0.163), UK._rz(q[0]))
    pts.append(to_w(T))
    T = UK._m(T, UK._m(UK._t(0, 0.138, 0), UK._ry(q[1] + math.pi / 2)))
    pts.append(to_w(T))
    T = UK._m(T, UK._m(UK._t(0, -0.131, 0.425), UK._ry(q[2])))
    pts.append(to_w(T))
    T = UK._m(T, UK._m(UK._t(0, 0, 0.392), UK._ry(q[3] + math.pi / 2)))
    pts.append(to_w(T))
    T = UK._m(T, UK._m(UK._t(0, 0.127, 0), UK._rz(q[4])))
    pts.append(to_w(T))
    T = UK._m(T, UK._m(UK._t(0, 0, 0.1), UK._ry(q[5])))
    pts.append(to_w(T))
    T = UK._m(T, UK._t(0, UK.TOOL_SLOT + L.UR_TOOL, 0))
    pts.append(to_w(T))
    return pts


def scara_joint_positions(q):
    bx, by, bz, byaw = L.SCARA_BASE
    cb, sb = math.cos(byaw), math.sin(byaw)

    def tw(x, y, z):
        return (bx + cb * x - sb * y, by + sb * x + cb * y, bz + z)

    q1, q2, d, _ = q
    p0 = tw(0, 0, 0)
    p1 = tw(SK.J1[0], SK.J1[1], 0.22)
    c1, s1 = math.cos(q1), math.sin(q1)
    j2x = SK.J1[0] + c1 * SK.A[0] - s1 * SK.A[1]
    j2y = SK.J1[1] + s1 * SK.A[0] + c1 * SK.A[1]
    p2 = tw(j2x, j2y, 0.22)
    c12, s12 = math.cos(q1 + q2), math.sin(q1 + q2)
    sx = j2x + c12 * SK.B[0] - s12 * SK.B[1]
    sy = j2y + s12 * SK.B[0] + c12 * SK.B[1]
    p3 = tw(sx, sy, 0.36)
    p4 = tw(sx, sy, SK.HAND_Z0 + d - L.SCARA_TOOL)
    return [p0, p1, p2, p3, p4]


def box_faces(cx, cy, cz, sx, sy, sz):
    hx, hy, hz = sx / 2, sy / 2, sz / 2
    v = [
        (cx - hx, cy - hy, cz - hz), (cx + hx, cy - hy, cz - hz),
        (cx + hx, cy + hy, cz - hz), (cx - hx, cy + hy, cz - hz),
        (cx - hx, cy - hy, cz + hz), (cx + hx, cy - hy, cz + hz),
        (cx + hx, cy + hy, cz + hz), (cx - hx, cy + hy, cz + hz),
    ]
    return [
        [v[0], v[1], v[2], v[3]], [v[4], v[5], v[6], v[7]],
        [v[0], v[1], v[5], v[4]], [v[2], v[3], v[7], v[6]],
        [v[1], v[2], v[6], v[5]], [v[3], v[0], v[4], v[7]],
    ]


def record_snapshots(t_end=46.0):
    dt_ms = 16
    bus, defs = {}, {}

    def reg(name, pos=(0, 0, 0), rot=(0, 0, 1, 0), parent=None, bbox=None, bbox_dz=0.0):
        n = TCS._Node(name, pos, rot, parent, bbox, bbox_dz)
        defs[name] = n
        return n

    for k in ("LAMP_RED", "LAMP_AMBER", "LAMP_GREEN", "VISION_BEAM_APP", "DELTA_VAC_APP"):
        reg(k)
    reg("DOOR", (L.DOOR[0] - L.DOOR[2] / 2, L.DOOR[1], 0))
    cart_node = reg("CART", (L.CART[0], L.CART[1], 0), bbox=("box", 0.33, 0.25), bbox_dz=0.30)
    op_node = reg("OPERATOR", (L.OPERATOR_HOME[0], L.OPERATOR_HOME[1], 1.27), (0, 0, 1, math.pi))
    trays = []
    for i in range(L.MAG_COUNT + 1):
        pos = (L.MAG[0], L.MAG[1], L.TABLE_Z + i * L.TRAY_H) if i < L.MAG_COUNT else (L.STATION[0], L.STATION[1], L.TABLE_Z)
        trays.append(reg(f"TRAY_{i}", pos, bbox=("box", L.TRAY_L / 2, L.TRAY_W / 2)))
    parts = [reg(f"PART_{i}", (-3.0, -4.0, -0.5), bbox=("cyl", L.PART_R)) for i in range(56)]

    delta_self = TCS._Node("DELTA", L.DELTA_BASE[:3], (0, 0, 1, L.DELTA_BASE[3]))
    d_motors = [TCS._Motor(0.3) for _ in range(3)]
    d_elbows = [reg(f"DELTA_ELBOW_{i}", parent=delta_self) for i in range(3)]
    for i in range(3):
        for s in ("A", "B"):
            reg(f"DELTA_ROD_{i}{s}", parent=delta_self)
        for s in ("T", "B"):
            reg(f"DELTA_SPRING_{i}{s}", parent=delta_self)
    d_eff = reg("DELTA_EFF", parent=delta_self)
    reg("DELTA_TCP", (0, 0, -L.DELTA_TOOL), parent=d_eff)

    scara_self = TCS._Node("SCARA", L.SCARA_BASE[:3], (0, 0, 1, L.SCARA_BASE[3]))
    s_motors = [TCS._Motor(0.0) for _ in range(4)]
    scara_tcp = reg("SCARA_TCP", parent=scara_self)

    ur_self = TCS._Node("UR", L.UR_BASE[:3], (0, 0, 1, L.UR_BASE[3]))
    u_motors = [TCS._Motor(q) for q in L.UR_Q_HOME]
    f_motors = [TCS._Motor(0.0), TCS._Motor(0.0)]
    ur_tcp = reg("UR_TCP", parent=ur_self)
    plc_self = TCS._Node("PLC")

    def update_fk():
        for i in range(3):
            d_elbows[i].getField("translation").setSFVec3f(list(DK.elbow_pos(i, d_motors[i].pos)))
        sx, sy, sz, syaw = SK.fk([m.pos for m in s_motors], L.SCARA_TOOL)
        scara_tcp.getField("translation").setSFVec3f([sx, sy, sz])
        scara_tcp.getField("rotation").setSFRotation([0, 0, 1, syaw])
        T = UK.fk([m.pos for m in u_motors], L.UR_TOOL)
        ur_tcp.getField("translation").setSFVec3f([T[0][3], T[1][3], T[2][3]])
        from motion import axis_angle
        ur_tcp.getField("rotation").setSFRotation(axis_angle([row[:3] for row in T[:3]]))

    update_fk()
    devices = {
        "delta": {
            **{f"delta_motor_{i}": d_motors[i] for i in range(3)},
            **{f"delta_sensor_{i}": TCS._PosSensor(d_motors[i]) for i in range(3)},
            "delta_rx": TCS._Receiver(bus, 1), "delta_tx": TCS._Emitter(bus, 2),
        },
        "scara": {
            **{f"{n}_motor": s_motors[i] for i, n in enumerate(("base_arm", "arm", "shaft_linear", "shaft_rotation"))},
            **{f"{n}_position": TCS._PosSensor(s_motors[i]) for i, n in enumerate(("base_arm", "arm", "shaft_linear", "shaft_rotation"))},
            "scara_rx": TCS._Receiver(bus, 3), "scara_tx": TCS._Emitter(bus, 4), "epson_led": TCS._LED(),
        },
        "ur": {
            **{n: u_motors[i] for i, n in enumerate((
                "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"))},
            **{f"{n}_sensor": TCS._PosSensor(u_motors[i]) for i, n in enumerate((
                "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"))},
            "finger_l_motor": f_motors[0], "finger_r_motor": f_motors[1],
            "ur_rx": TCS._Receiver(bus, 5), "ur_tx": TCS._Emitter(bus, 6),
        },
        "op": {"op_rx": TCS._Receiver(bus, 7)},
        "plc": {
            "B1": TCS._DistSensor((L.DELTA_PICK_X, L.CONV1_Y - 0.16, L.CONV1_Z + 0.018), math.pi / 2, parts),
            "B5": TCS._DistSensor((L.ACCU1_X, L.CONV1_Y - 0.16, L.CONV1_Z + 0.018), math.pi / 2, parts),
            "B2": TCS._DistSensor((L.DELTA_DROP[0], L.CONV2_Y - 0.09, L.CONV2_Z + 0.018), math.pi / 2, parts),
            "B3": TCS._DistSensor((L.PICK[0], L.CONV2_Y - 0.09, L.CONV2_Z + 0.018), math.pi / 2, parts),
            "B6": TCS._DistSensor((L.ACCU2_X, L.CONV2_Y - 0.09, L.CONV2_Z + 0.018), math.pi / 2, parts),
            "B4": TCS._DistSensor((L.STATION[0], L.STATION[1] - 0.20, L.TABLE_Z + 0.025), math.pi / 2, trays),
            "B7": TCS._DistSensor((L.CART[0] + 0.45, L.CART[1], 0.30), math.pi, [cart_node]),
            "to_delta": TCS._Emitter(bus, 1), "from_delta": TCS._Receiver(bus, 2),
            "to_scara": TCS._Emitter(bus, 3), "from_scara": TCS._Receiver(bus, 4),
            "to_ur": TCS._Emitter(bus, 5), "from_ur": TCS._Receiver(bus, 6),
            "to_operator": TCS._Emitter(bus, 7),
        },
    }
    self_nodes = {"delta": delta_self, "scara": scara_self, "ur": ur_self, "op": op_node, "plc": plc_self}
    sim = {"t": 0.0}
    bar_start = threading.Barrier(6)
    bar_end = threading.Barrier(6)
    stop_flag = {"stop": False}
    tls = threading.local()
    labels = {}

    class RecSup:
        def __init__(self):
            self._who = tls.who

        def getBasicTimeStep(self):
            return dt_ms

        def getTime(self):
            return sim["t"]

        def getDevice(self, name):
            return devices[self._who][name]

        def getFromDef(self, name):
            return defs.get(name)

        def getSelf(self):
            return self_nodes[self._who]

        def getKeyboard(self):
            return TCS._Keyboard()

        def setLabel(self, idx, text, *_a):
            labels[idx] = text

        def simulationQuit(self, _s):
            stop_flag["stop"] = True

        def step(self, _dt):
            bar_end.wait()
            bar_start.wait()
            return -1 if stop_flag["stop"] else 0

    mock_mod = types.ModuleType("controller")
    mock_mod.Supervisor = RecSup
    mock_mod.Keyboard = TCS._Keyboard
    sys.modules["controller"] = mock_mod

    scripts = [
        ("delta", os.path.join(ROOT, "controllers", "delta_robot", "delta_robot.py")),
        ("scara", os.path.join(ROOT, "controllers", "scara_robot", "scara_robot.py")),
        ("ur", os.path.join(ROOT, "controllers", "ur_robot", "ur_robot.py")),
        ("op", os.path.join(ROOT, "controllers", "operator", "operator.py")),
        ("plc", os.path.join(ROOT, "controllers", "cell_plc", "cell_plc.py")),
    ]

    def runner(who, path):
        tls.who = who
        runpy.run_path(path, run_name="__main__")

    for who, path in scripts:
        sys.argv = [os.path.basename(path)]
        threading.Thread(target=runner, args=(who, path), daemon=True).start()
    bar_end.wait(timeout=10.0)

    frames = []
    sent_walk = False
    steps = int(t_end / (dt_ms / 1000.0))
    for k in range(steps):
        update_fk()
        sim["t"] += dt_ms / 1000.0
        if not sent_walk and sim["t"] >= 28.0:
            plc_self.getField("customData").setSFString("P")
            sent_walk = True
        bar_start.wait(timeout=10.0)
        bar_end.wait(timeout=10.0)
        if k % 15 == 0:  # every 0.24 s
            frames.append(dict(
                t=sim["t"],
                dq=[m.pos for m in d_motors],
                sq=[m.pos for m in s_motors],
                uq=[m.pos for m in u_motors],
                parts=[(i, p.getPosition()) for i, p in enumerate(parts) if p.getPosition()[2] > 0.0],
                trays=[tr.getPosition() for tr in trays],
                cart=cart_node.getPosition(),
                op=op_node.getPosition(),
                status=labels.get(0, ""),
                counters=labels.get(1, ""),
            ))
    stop_flag["stop"] = True
    bar_start.wait(timeout=5.0)
    return frames


def draw_frame(ax, fr, elev=28, azim=-56, xlim=(-2.8, 2.5), ylim=(-1.7, 1.3), zlim=(0, 2.3), title=None):
    ax.set_facecolor("#171b21")
    ax.figure.patch.set_facecolor("#171b21")
    # Floor grid & scanner zones
    sx, sy = L.SCANNER
    angs = [math.pi + math.pi * i / 32 for i in range(33)]
    for rad, col, al in [(L.WARN_R, "#f5b700", 0.20), (L.STOP_R, "#e5383b", 0.28)]:
        poly = [(sx, sy, 0.005)] + [(sx + rad * math.cos(a), sy + rad * math.sin(a), 0.005) for a in angs]
        ax.add_collection3d(Poly3DCollection([poly], facecolors=col, edgecolors="none", alpha=al))

    # Conveyors + Table + Cart + Feeder
    solids = [
        ((L.CONV1_X0 + L.CONV1_X1) / 2, L.CONV1_Y, L.CONV1_Z - 0.03, L.CONV1_X1 - L.CONV1_X0, L.CONV1_W, 0.06, "#2c313a", 0.92),
        (L.CONV1_X0 - 0.30, L.CONV1_Y, 0.66, 0.50, 0.66, 1.32, "#7b8490", 0.70),
        ((L.CONV2_X0 + L.CONV2_X1) / 2, L.CONV2_Y, L.CONV2_Z - 0.03, L.CONV2_X1 - L.CONV2_X0, L.CONV2_W, 0.06, "#2c313a", 0.92),
        ((L.TABLE_X0 + L.TABLE_X1) / 2, (L.TABLE_Y0 + L.TABLE_Y1) / 2, L.TABLE_Z - 0.02,
         L.TABLE_X1 - L.TABLE_X0, L.TABLE_Y1 - L.TABLE_Y0, 0.04, "#59626e", 0.88),
        (fr["cart"][0], fr["cart"][1], L.CART_TOP / 2, 0.66, 0.50, L.CART_TOP, "#3c4654", 0.85),
    ]
    for cx, cy, cz, sx_, sy_, sz_, col, al in solids:
        ax.add_collection3d(Poly3DCollection(box_faces(cx, cy, cz, sx_, sy_, sz_), facecolors=col, edgecolors="#1f242c", linewidths=0.4, alpha=al))

    # Safety fence perimeter outline
    fx0, fx1, fy0, fy1 = L.FENCE
    for a, b in [((fx0, fy0), (L.GATE[0], fy0)), ((L.GATE[1], fy0), (fx1, fy0)),
                 ((fx0, fy1), (fx1, fy1)), ((fx1, fy0), (fx1, fy1)), ((fx0, fy0), (fx0, fy1))]:
        ax.plot([a[0], b[0]], [a[1], b[1]], [0.02, 0.02], color="#f5c400", lw=1.6, alpha=0.8)
        ax.plot([a[0], b[0]], [a[1], b[1]], [2.05, 2.05], color="#f5c400", lw=1.1, alpha=0.45)

    # Delta portal frame
    dbx, dby, dbz, _ = L.DELTA_BASE
    px, py, ptz = L.PORTAL_HX, L.PORTAL_HY, L.PORTAL_TOP_Z
    for sx_ in (-1, 1):
        for sy_ in (-1, 1):
            ax.plot([dbx + sx_ * px] * 2, [dby + sy_ * py] * 2, [0, ptz], color="#adb5bd", lw=2.4)
    for sy_ in (-1, 1):
        ax.plot([dbx - px, dbx + px], [dby + sy_ * py] * 2, [ptz, ptz], color="#adb5bd", lw=2.4)
    for sx_ in (-1, 1):
        ax.plot([dbx + sx_ * px] * 2, [dby - py, dby + py], [ptz, ptz], color="#adb5bd", lw=2.4)

    # Trays & parts
    for tx, ty, tz in fr["trays"]:
        ax.add_collection3d(Poly3DCollection(box_faces(tx, ty, tz + L.TRAY_H / 2, L.TRAY_L, L.TRAY_W, L.TRAY_H * 0.9),
                                             facecolors="#1d5bbf", edgecolors="#0d2c66", linewidths=0.5, alpha=0.88))
    pcols = ("#e0ac4b", "#3a86ff", "#d96b38")
    for pid, (px_, py_, pz_) in fr["parts"]:
        ax.scatter([px_], [py_], [pz_], color=pcols[pid % 3], s=32, edgecolors="#111", linewidths=0.4, depthshade=False)

    # Robot 1: Clavel Delta (housing + 3 upper arms + 6 parallelogram carbon rods + effector)
    dq = fr["dq"]
    tcp_b = DK.fk(dq, L.DELTA_TOOL)
    P_w = (dbx + tcp_b[0], dby + tcp_b[1], dbz + tcp_b[2] + L.DELTA_TOOL)
    tcp_w = (P_w[0], P_w[1], P_w[2] - L.DELTA_TOOL)
    ax.scatter([dbx], [dby], [dbz + 0.08], color="#e9ecef", s=160, marker="h", edgecolors="#495057", depthshade=False)
    for i in range(3):
        ui, vi = DK.U[i], DK.V[i]
        B_w = (dbx + DK.R * ui[0], dby + DK.R * ui[1], dbz)
        eb = DK.elbow_pos(i, dq[i])
        E_w = (dbx + eb[0], dby + eb[1], dbz + eb[2])
        J_w = (P_w[0] + DK.EE_R * ui[0], P_w[1] + DK.EE_R * ui[1], P_w[2])
        ax.plot([B_w[0], E_w[0]], [B_w[1], E_w[1]], [B_w[2], E_w[2]], color="#f1f3f5", lw=3.2)
        for sgn in (-1, 1):
            ax.plot([E_w[0] + sgn * DK.W * vi[0], J_w[0] + sgn * DK.W * vi[0]],
                    [E_w[1] + sgn * DK.W * vi[1], J_w[1] + sgn * DK.W * vi[1]],
                    [E_w[2], J_w[2]], color="#38b6ff", lw=1.5)
    ax.plot([P_w[0], tcp_w[0]], [P_w[1], tcp_w[1]], [P_w[2], tcp_w[2]], color="#4dabf7", lw=2.8)

    # Robot 2: Epson SCARA T6
    spts = scara_joint_positions(fr["sq"])
    ax.plot([p[0] for p in spts[:3]], [p[1] for p in spts[:3]], [p[2] for p in spts[:3]], color="#f8f9fa", lw=4.5)
    ax.plot([spts[2][0], spts[3][0], spts[4][0]], [spts[2][1], spts[3][1], spts[4][1]],
            [spts[2][2], spts[3][2], spts[4][2]], color="#ffd43b", lw=2.6)

    # Robot 3: UR5e cobot
    upts = ur_joint_positions(fr["uq"])
    ax.plot([p[0] for p in upts], [p[1] for p in upts], [p[2] for p in upts], color="#5bc0eb", lw=3.8)
    ax.scatter([p[0] for p in upts[:-1]], [p[1] for p in upts[:-1]], [p[2] for p in upts[:-1]],
               color="#1c2541", s=24, depthshade=False)

    # Operator
    ox, oy, oz = fr["op"]
    ax.plot([ox, ox], [oy, oy], [0.05, 1.55], color="#ff7b00", lw=5.0)
    ax.scatter([ox], [oy], [1.72], color="#ffd166", s=65, depthshade=False)

    ax.view_init(elev=elev, azim=azim)
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_zlim(*zlim)
    try:
        ax.set_box_aspect((xlim[1] - xlim[0], ylim[1] - ylim[0], zlim[1] - zlim[0]))
    except Exception:
        pass
    ax.set_axis_off()
    hdr = title or fr["status"] or "Delta + Epson SCARA T6 + UR5e cell"
    ax.text2D(0.02, 0.95, hdr, transform=ax.transAxes, color="#f8f9fa", fontsize=11, fontweight="bold", family="monospace")
    ax.text2D(0.02, 0.90, f"t = {fr['t']:5.1f} s   {fr['counters']}", transform=ax.transAxes, color="#ffd43b", fontsize=9, family="monospace")


def save_shot(fr, path, **kw):
    fig = plt.figure(figsize=(10.5, 6.2), dpi=130)
    ax = fig.add_subplot(111, projection="3d")
    fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
    draw_frame(ax, fr, **kw)
    tmp_png = path + ".png"
    fig.savefig(tmp_png, dpi=130, facecolor=fig.get_facecolor())
    plt.close(fig)
    Image.open(tmp_png).convert("RGB").save(path, quality=90)
    os.remove(tmp_png)


def main():
    docs = os.path.join(ROOT, "docs")
    os.makedirs(docs, exist_ok=True)
    frames = record_snapshots(44.0)

    def nearest(t_sec):
        return min(frames, key=lambda f_: abs(f_["t"] - t_sec))

    save_shot(nearest(6.0), os.path.join(docs, "overview.jpg"), elev=27, azim=-55,
              title="Delta + Epson SCARA T6 + UR5e  |  OVERVIEW")
    save_shot(nearest(8.2), os.path.join(docs, "delta_sort.jpg"), elev=24, azim=-68,
              xlim=(-2.2, -0.3), ylim=(-0.6, 0.9), zlim=(0.4, 2.25),
              title="Clavel 3-RRR Delta  |  3-LANE VISION SINGULATION")
    save_shot(nearest(12.6), os.path.join(docs, "scara_place.jpg"), elev=30, azim=-52,
              xlim=(-0.65, 0.75), ylim=(-0.45, 0.65), zlim=(0.55, 1.55),
              title="Epson SCARA T6-602S  |  4-POCKET TRAY KITTING")
    save_shot(nearest(19.2), os.path.join(docs, "ur_swap.jpg"), elev=26, azim=-48,
              xlim=(-0.1, 1.35), ylim=(-0.85, 0.75), zlim=(0.3, 1.75),
              title="Universal Robots UR5e  |  TRAY SWAP")
    save_shot(nearest(22.0), os.path.join(docs, "ur_cart.jpg"), elev=25, azim=-58,
              xlim=(0.1, 1.55), ylim=(-1.15, 0.45), zlim=(0.0, 1.65),
              title="UR5e Palletizing  |  2x2x2 OUTFEED CART")
    save_shot(nearest(26.0), os.path.join(docs, "top.jpg"), elev=88, azim=-90,
              xlim=(-2.9, 2.6), ylim=(-1.8, 1.3), zlim=(0.0, 2.3),
              title="Plan View  |  CONV1 -> DELTA -> CONV2 -> SCARA -> UR5e -> CART")
    save_shot(nearest(30.4), os.path.join(docs, "operator.jpg"), elev=28, azim=-50,
              xlim=(-0.5, 2.5), ylim=(-1.9, 1.0), zlim=(0.0, 2.2),
              title="Safety Area Scanner  |  PROTECTIVE STOP (CAT. 2)")

    # Animated cycle.gif (every 3rd recorded frame = ~0.72 s simulated step, smooth & compact)
    gif_imgs = []
    for fr in frames[4::3][:44]:
        fig = plt.figure(figsize=(8.0, 4.7), dpi=95)
        ax = fig.add_subplot(111, projection="3d")
        fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
        draw_frame(ax, fr, elev=27, azim=-55)
        tmp = os.path.join(docs, "_fr.png")
        fig.savefig(tmp, dpi=95, facecolor=fig.get_facecolor())
        plt.close(fig)
        gif_imgs.append(Image.open(tmp).convert("P", palette=Image.Palette.ADAPTIVE, colors=128))
    os.remove(os.path.join(docs, "_fr.png"))
    gif_imgs[0].save(
        os.path.join(docs, "cycle.gif"),
        save_all=True, append_images=gif_imgs[1:], duration=110, loop=0, optimize=True,
    )
    print("rendered docs media:", sorted(os.listdir(docs)))


if __name__ == "__main__":
    main()
