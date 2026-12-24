"""Offline VRML structural validator + full 280 s multi-controller simulation test.

Validates:
  1. Balanced brackets/braces, DEF/USE definitions, device names and radio channels across worlds/*.wbt and protos/*.proto.
  2. Full 280 s closed-loop execution of the actual PLC, Delta, SCARA, UR5e, and Operator controller code with simulated
     3D scene-tree transforms, DistanceSensor rays, motors/position sensors, radios, and scripted E-stop + scanner events.
"""
import importlib.util
import math
import os
import re
import runpy
import sys
import types

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "lib"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "delta_robot"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "scara_robot"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "ur_robot"))

import layout as L  # noqa: E402
import delta_kin  # noqa: E402
import scara_kin  # noqa: E402
import ur5e_kin  # noqa: E402


def _check_balanced(path):
    s = open(path, encoding="utf-8").read()
    # strip template blocks %< ... >% and # comments outside quotes
    s = re.sub(r"%<.*?>%", "", s, flags=re.S)
    lines = []
    for ln in s.splitlines():
        in_q = False
        out = []
        for ch in ln:
            if ch == '"':
                in_q = not in_q
            if ch == "#" and not in_q:
                break
            out.append(ch)
        lines.append("".join(out))
    clean = "\n".join(lines)
    stack = []
    pairs = {"{": "}", "[": "]"}
    in_q = False
    for ch in clean:
        if ch == '"':
            in_q = not in_q
        elif not in_q:
            if ch in pairs:
                stack.append(pairs[ch])
            elif ch in ("}", "]"):
                assert stack and stack[-1] == ch, f"Unbalanced {ch} in {path}"
                stack.pop()
    assert not stack, f"Unclosed {stack} in {path}"
    defs = set(re.findall(r"\bDEF\s+([A-Za-z0-9_]+)\b", clean))
    uses = set(re.findall(r"\bUSE\s+([A-Za-z0-9_]+)\b", clean))
    missing = uses - defs
    assert not missing, f"USE without DEF in {path}: {missing}"
    return clean, defs


def test_vrml_world_and_protos_valid():
    wbt_path = os.path.join(ROOT, "worlds", "scara_delta_ur_cell.wbt")
    delta_proto = os.path.join(ROOT, "protos", "DeltaCell.proto")
    scara_proto = os.path.join(ROOT, "protos", "ScaraT6Cell.proto")
    wbt, w_defs = _check_balanced(wbt_path)
    dp, _ = _check_balanced(delta_proto)
    sp, _ = _check_balanced(scara_proto)

    # Check every DEF expected by cell_plc, delta_robot, scara_robot, ur_robot, media_recorder
    required_defs = (
        {"VIEW", "CART", "DOOR", "OPERATOR", "LAMP_RED", "LAMP_AMBER", "LAMP_GREEN", "VISION_BEAM_APP",
         "DELTA_EFF", "DELTA_TCP", "DELTA_VAC_APP", "DELTA_ELBOW_0", "DELTA_ELBOW_1", "DELTA_ELBOW_2",
         "SCARA_TCP", "UR_TCP"}
        | {f"DELTA_ROD_{i}{s}" for i in range(3) for s in ("A", "B")}
        | {f"DELTA_SPRING_{i}{s}" for i in range(3) for s in ("T", "B")}
        | {f"PART_{i}" for i in range(56)}
        | {f"TRAY_{i}" for i in range(L.MAG_COUNT + 1)}
    )
    assert required_defs.issubset(w_defs), f"Missing world DEFs: {required_defs - w_defs}"

    # Check devices in DeltaCell.proto, ScaraT6Cell.proto, and world
    for i in range(3):
        assert f'name "delta_motor_{i}"' in dp
        assert f'name "delta_sensor_{i}"' in dp
    for n in ("base_arm", "arm", "shaft_linear", "shaft_rotation"):
        assert f'name "{n}_motor"' in sp
        assert f'name "{n}_position"' in sp
    for s_name in ("B1", "B5", "B2", "B3", "B6", "B4", "B7",
                   "to_delta", "from_delta", "to_scara", "from_scara", "to_ur", "from_ur", "to_operator",
                   "delta_rx", "delta_tx", "scara_rx", "scara_tx", "ur_rx", "ur_tx", "op_rx",
                   "finger_l_motor", "finger_r_motor"):
        assert f'name "{s_name}"' in wbt, f"Missing device {s_name} in world"


# ------------------------------------------------------------------ Closed-loop multi-controller harness
def _aa_to_mat(rot):
    ax, ay, az, ang = rot
    n = math.hypot(ax, ay, az)
    if n < 1e-9 or abs(ang) < 1e-12:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    ax, ay, az = ax / n, ay / n, az / n
    c, s = math.cos(ang), math.sin(ang)
    t = 1.0 - c
    return [
        [t * ax * ax + c, t * ax * ay - s * az, t * ax * az + s * ay],
        [t * ax * ay + s * az, t * ay * ay + c, t * ay * az - s * ax],
        [t * ax * az - s * ay, t * ay * az + s * ax, t * az * az + c],
    ]


def _mul3(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _mv3(A, v):
    return [sum(A[i][k] * v[k] for k in range(3)) for i in range(3)]


class _Field:
    def __init__(self, val):
        self.val = val

    def getSFVec3f(self):
        return list(self.val)

    def setSFVec3f(self, v):
        self.val = [float(x) for x in v]

    def getSFRotation(self):
        return list(self.val)

    def setSFRotation(self, v):
        self.val = [float(x) for x in v]

    def getSFColor(self):
        return list(self.val)

    def setSFColor(self, v):
        self.val = [float(x) for x in v]

    def getSFString(self):
        return str(self.val)

    def setSFString(self, v):
        self.val = str(v)

    def setSFFloat(self, v):
        self.val = float(v)


class _Node:
    def __init__(self, def_name="", pos=(0.0, 0.0, 0.0), rot=(0.0, 0.0, 1.0, 0.0), parent=None, bbox=None, bbox_dz=0.0):
        self.def_name = def_name
        self.parent = parent
        self.bbox = bbox   # ("cyl", r) or ("box", hx, hy)
        self.bbox_dz = bbox_dz
        self.fields = {
            "translation": _Field(list(pos)),
            "rotation": _Field(list(rot)),
            "emissiveColor": _Field([0.0, 0.0, 0.0]),
            "customData": _Field(""),
        }
        for j in ("leftLegAngle", "leftLowerLegAngle", "rightLegAngle", "rightLowerLegAngle",
                  "leftArmAngle", "rightArmAngle", "leftLowerArmAngle", "rightLowerArmAngle"):
            self.fields[j] = _Field(0.0)

    def getDef(self):
        return self.def_name

    def getField(self, name):
        return self.fields[name]

    def _world_pose(self):
        lp = self.fields["translation"].val
        lr = _aa_to_mat(self.fields["rotation"].val)
        if self.parent is None:
            return lp, lr
        pp, pr = self.parent._world_pose()
        wp = _mv3(pr, lp)
        return [pp[0] + wp[0], pp[1] + wp[1], pp[2] + wp[2]], _mul3(pr, lr)

    def getPosition(self):
        return self._world_pose()[0]

    def getOrientation(self):
        R = self._world_pose()[1]
        return [R[0][0], R[0][1], R[0][2], R[1][0], R[1][1], R[1][2], R[2][0], R[2][1], R[2][2]]


class _Motor:
    def __init__(self, q0=0.0):
        self.pos = q0

    def setPosition(self, v):
        self.pos = float(v)


class _PosSensor:
    def __init__(self, motor):
        self.motor = motor

    def enable(self, _dt):
        pass

    def getValue(self):
        return self.motor.pos


class _LED:
    def set(self, _v):
        pass


class _Emitter:
    def __init__(self, bus, ch):
        self.bus, self.ch = bus, ch

    def send(self, s):
        for q in self.bus.get(self.ch, []):
            q.append(s)


class _Receiver:
    def __init__(self, bus, ch):
        self.q = []
        bus.setdefault(ch, []).append(self.q)

    def enable(self, _dt):
        pass

    def getQueueLength(self):
        return len(self.q)

    def getString(self):
        return self.q[0]

    def nextPacket(self):
        self.q.pop(0)


class _Keyboard:
    def enable(self, _dt):
        pass

    def getKey(self):
        return -1


class _DistSensor:
    def __init__(self, pos, yaw, targets):
        self.pos = pos
        self.dir = (math.cos(yaw), math.sin(yaw))
        self.targets = targets

    def enable(self, _dt):
        pass

    def getValue(self):
        best = 0.5
        ox, oy, oz = self.pos
        dx, dy = self.dir
        for n in self.targets:
            px, py, pz = n.getPosition()
            if abs((pz + n.bbox_dz) - oz) > 0.20:
                continue
            rx, ry = px - ox, py - oy
            along = rx * dx + ry * dy
            perp = abs(-rx * dy + ry * dx)
            if along <= 0.0:
                continue
            kind = n.bbox[0]
            if kind == "cyl":
                r = n.bbox[1]
                if perp <= r:
                    d = along - math.sqrt(max(0.0, r * r - perp * perp))
                    best = min(best, max(0.0, d))
            else:
                hx, hy = n.bbox[1], n.bbox[2]
                if abs(dx) > 0.5 and abs(ry) <= hy:
                    best = min(best, max(0.0, along - hx))
                elif abs(dy) > 0.5 and abs(rx) <= hx:
                    best = min(best, max(0.0, along - hy))
        return best


def test_full_cell_end_to_end_smoke_simulation():
    """Steps all 5 controllers together at 16 ms for 280 s and asserts the PLC --smoke=280 verdict is PASS."""
    dt_ms = 16
    bus = {}
    defs = {}

    def reg(name, pos=(0, 0, 0), rot=(0, 0, 1, 0), parent=None, bbox=None, bbox_dz=0.0):
        n = _Node(name, pos, rot, parent, bbox, bbox_dz)
        defs[name] = n
        return n

    # Static / kinematic cell nodes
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

    # Robot 1: Delta
    delta_self = _Node("DELTA", L.DELTA_BASE[:3], (0, 0, 1, L.DELTA_BASE[3]))
    d_motors = [_Motor(0.3) for _ in range(3)]
    d_elbows = [reg(f"DELTA_ELBOW_{i}", parent=delta_self) for i in range(3)]
    for i in range(3):
        for s in ("A", "B"):
            reg(f"DELTA_ROD_{i}{s}", parent=delta_self)
        for s in ("T", "B"):
            reg(f"DELTA_SPRING_{i}{s}", parent=delta_self)
    d_eff = reg("DELTA_EFF", parent=delta_self)
    reg("DELTA_TCP", (0, 0, -L.DELTA_TOOL), parent=d_eff)

    # Robot 2: SCARA
    scara_self = _Node("SCARA", L.SCARA_BASE[:3], (0, 0, 1, L.SCARA_BASE[3]))
    s_motors = [_Motor(0.0) for _ in range(4)]
    scara_tcp = reg("SCARA_TCP", parent=scara_self)

    # Robot 3: UR5e
    ur_self = _Node("UR", L.UR_BASE[:3], (0, 0, 1, L.UR_BASE[3]))
    u_motors = [_Motor(q) for q in L.UR_Q_HOME]
    f_motors = [_Motor(0.0), _Motor(0.0)]
    ur_tcp = reg("UR_TCP", parent=ur_self)

    plc_self = _Node("PLC")

    def update_robot_kinematics():
        for i in range(3):
            d_elbows[i].getField("translation").setSFVec3f(list(delta_kin.elbow_pos(i, d_motors[i].pos)))
        sx, sy, sz, syaw = scara_kin.fk([m.pos for m in s_motors], L.SCARA_TOOL)
        scara_tcp.getField("translation").setSFVec3f([sx, sy, sz])
        scara_tcp.getField("rotation").setSFRotation([0, 0, 1, syaw])
        T = ur5e_kin.fk([m.pos for m in u_motors], L.UR_TOOL)
        ur_tcp.getField("translation").setSFVec3f([T[0][3], T[1][3], T[2][3]])
        from motion import axis_angle
        ur_tcp.getField("rotation").setSFRotation(axis_angle([row[:3] for row in T[:3]]))

    update_robot_kinematics()

    devices = {
        "delta": {
            **{f"delta_motor_{i}": d_motors[i] for i in range(3)},
            **{f"delta_sensor_{i}": _PosSensor(d_motors[i]) for i in range(3)},
            "delta_rx": _Receiver(bus, 1), "delta_tx": _Emitter(bus, 2),
        },
        "scara": {
            **{f"{n}_motor": s_motors[i] for i, n in enumerate(("base_arm", "arm", "shaft_linear", "shaft_rotation"))},
            **{f"{n}_position": _PosSensor(s_motors[i]) for i, n in enumerate(("base_arm", "arm", "shaft_linear", "shaft_rotation"))},
            "scara_rx": _Receiver(bus, 3), "scara_tx": _Emitter(bus, 4), "epson_led": _LED(),
        },
        "ur": {
            **{n: u_motors[i] for i, n in enumerate((
                "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"))},
            **{f"{n}_sensor": _PosSensor(u_motors[i]) for i, n in enumerate((
                "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"))},
            "finger_l_motor": f_motors[0], "finger_r_motor": f_motors[1],
            "ur_rx": _Receiver(bus, 5), "ur_tx": _Emitter(bus, 6),
        },
        "op": {"op_rx": _Receiver(bus, 7)},
        "plc": {
            "B1": _DistSensor((L.DELTA_PICK_X, L.CONV1_Y - 0.16, L.CONV1_Z + 0.018), math.pi / 2, parts),
            "B5": _DistSensor((L.ACCU1_X, L.CONV1_Y - 0.16, L.CONV1_Z + 0.018), math.pi / 2, parts),
            "B2": _DistSensor((L.DELTA_DROP[0], L.CONV2_Y - 0.09, L.CONV2_Z + 0.018), math.pi / 2, parts),
            "B3": _DistSensor((L.PICK[0], L.CONV2_Y - 0.09, L.CONV2_Z + 0.018), math.pi / 2, parts),
            "B6": _DistSensor((L.ACCU2_X, L.CONV2_Y - 0.09, L.CONV2_Z + 0.018), math.pi / 2, parts),
            "B4": _DistSensor((L.STATION[0], L.STATION[1] - 0.20, L.TABLE_Z + 0.025), math.pi / 2, trays),
            "B7": _DistSensor((L.CART[0] + 0.45, L.CART[1], 0.30), math.pi, [cart_node]),
            "to_delta": _Emitter(bus, 1), "from_delta": _Receiver(bus, 2),
            "to_scara": _Emitter(bus, 3), "from_scara": _Receiver(bus, 4),
            "to_ur": _Emitter(bus, 5), "from_ur": _Receiver(bus, 6),
            "to_operator": _Emitter(bus, 7),
        },
    }
    self_nodes = {"delta": delta_self, "scara": scara_self, "ur": ur_self, "op": op_node, "plc": plc_self}
    sim = {"t": 0.0, "quit": None, "who": None}

    class _StepYield(Exception):
        pass

    # Drive each controller as a coroutine via generator-based step() using greenlet-free state or threads?
    # Even simpler and deterministic: run each controller in a daemon thread synchronized by two barriers per tick!
    import threading
    n_ctrl = 5
    bar_start = threading.Barrier(n_ctrl + 1)
    bar_end = threading.Barrier(n_ctrl + 1)
    stop_flag = {"stop": False, "timeout": False}
    tls = threading.local()

    class MockSupervisor:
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
            return _Keyboard()

        def setLabel(self, *args):
            pass

        def simulationQuit(self, status):
            sim["quit"] = status
            stop_flag["stop"] = True

        def step(self, _dt):
            bar_end.wait()
            if stop_flag["stop"]:
                return -1
            bar_start.wait()
            # A normal simulationQuit can occur in the tick just released by
            # bar_start. Every mock controller must finish that same tick and
            # rendezvous at bar_end, even if a faster peer has already quit.
            # Only the scheduler's explicit timeout cancels a released tick.
            return -1 if stop_flag["timeout"] else 0

    mock_mod = types.ModuleType("controller")
    mock_mod.Supervisor = MockSupervisor
    mock_mod.Keyboard = _Keyboard
    old_ctrl = sys.modules.get("controller")
    old_argv = sys.argv[:]
    sys.modules["controller"] = mock_mod

    scripts = [
        ("delta", os.path.join(ROOT, "controllers", "delta_robot", "delta_robot.py"), ["delta_robot.py"]),
        ("scara", os.path.join(ROOT, "controllers", "scara_robot", "scara_robot.py"), ["scara_robot.py"]),
        ("ur", os.path.join(ROOT, "controllers", "ur_robot", "ur_robot.py"), ["ur_robot.py"]),
        ("op", os.path.join(ROOT, "controllers", "operator", "operator.py"), ["operator.py"]),
        ("plc", os.path.join(ROOT, "controllers", "cell_plc", "cell_plc.py"), ["cell_plc.py", "--smoke=280"]),
    ]
    errors = []

    def runner(who, path, argv):
        tls.who = who
        try:
            # patch sys.argv only during init
            runpy.run_path(path, run_name="__main__")
        except Exception as exc:  # pragma: no cover
            errors.append((who, exc))
            bar_end.abort()
            bar_start.abort()

    threads = []
    try:
        # Launch one by one up to their first step() call so sys.argv doesn't race
        for idx, (who, path, argv) in enumerate(scripts):
            sys.argv = argv
            t = threading.Thread(target=runner, args=(who, path, argv), daemon=True)
            threads.append(t)
            t.start()
        # Wait for all 5 controllers to reach their first step()
        bar_end.wait(timeout=10.0)
        max_steps = int(290.0 / (dt_ms / 1000.0))
        for _ in range(max_steps):
            update_robot_kinematics()
            sim["t"] += dt_ms / 1000.0
            bar_start.wait(timeout=10.0)
            bar_end.wait(timeout=10.0)
            if stop_flag["stop"]:
                break
        else:
            stop_flag["stop"] = True
            stop_flag["timeout"] = True
            bar_start.wait(timeout=5.0)
        for t in threads:
            t.join(timeout=5.0)
    finally:
        sys.argv = old_argv
        if old_ctrl is None:
            sys.modules.pop("controller", None)
        else:
            sys.modules["controller"] = old_ctrl

    assert not errors, errors
    assert all(not t.is_alive() for t in threads), "Mock controllers did not terminate"
    assert sim["quit"] == 0, f"Smoke simulation failed with exit status {sim['quit']}"
