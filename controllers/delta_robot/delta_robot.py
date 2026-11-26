"""Clavel 3-RRR Delta controller: picks multi-lane parts off primary vision belt CONV1 and singulates them onto CONV2.

PLC -> Delta (Receiver channel 1, JSON):
  {"cmd": "pick_place", "id": n, "part": DEF, "pick": [x, y, z], "place": [x, y, z]}   (world frame, TCP on part top)
  {"cmd": "hold"} / {"cmd": "release_hold"} / {"cmd": "speed", "value": 0..1}
Delta -> PLC (Emitter channel 2):
  {"evt": "ready", "fk_err": m}, {"evt": "picked", "id"}, {"evt": "placed", "id", "part"}, {"evt": "done", "id"},
  {"evt": "error", "msg"}
The three upper arms are driven by RotationalMotors; at each step the parallelogram carbon rod pairs, tension springs
and effector tool are posed from the measured joint angles so every closed kinematic loop closes to < 0.01 mm.
"""
import json
import math
import os
import sys

from controller import Supervisor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "lib"))
import layout as L  # noqa: E402
from motion import Carrier, Executor  # noqa: E402
from delta_kin import EE_R, L2, U, elbow_pos, fk, ik, link_poses  # noqa: E402

JOINT_SPEED = 8.5       # rad/s joint-interpolated transfer moves
DOWN_SPEED = 0.85       # m/s vertical pick/place strokes


class Delta(Supervisor):
    def __init__(self):
        super().__init__()
        self.dt = int(self.getBasicTimeStep())
        self.motors = [self.getDevice("delta_motor_%d" % i) for i in range(3)]
        self.sensors = [self.getDevice("delta_sensor_%d" % i) for i in range(3)]
        for s in self.sensors:
            s.enable(self.dt)
        self.rx = self.getDevice("delta_rx")
        self.rx.enable(self.dt)
        self.tx = self.getDevice("delta_tx")
        self.eff = self.getFromDef("DELTA_EFF")
        self.rods = [self.getFromDef("DELTA_ROD_%d%s" % (i, s)) for i in range(3) for s in ("A", "B")]
        self.springs = [self.getFromDef("DELTA_SPRING_%d%s" % (i, s)) for i in range(3) for s in ("T", "B")]
        self.elbows = [self.getFromDef("DELTA_ELBOW_%d" % i) for i in range(3)]
        vac_app = self.getFromDef("DELTA_VAC_APP")
        self.vac_led = vac_app.getField("emissiveColor") if vac_app else None
        self.carrier = Carrier(self, "DELTA_TCP")
        bp = self.getSelf().getPosition()
        R_ = self.getSelf().getOrientation()
        self.base = (bp[0], bp[1], bp[2], math.atan2(R_[3], R_[0]))
        self.job = None

    def send(self, **m):
        self.tx.send(json.dumps(m))

    def to_base(self, p):
        bx, by, bz, yaw = self.base
        c, s = math.cos(-yaw), math.sin(-yaw)
        u, v = p[0] - bx, p[1] - by
        return (c * u - s * v, s * u + c * v, p[2] - bz)

    def to_world(self, p):
        bx, by, bz, yaw = self.base
        c, s = math.cos(yaw), math.sin(yaw)
        return (bx + c * p[0] - s * p[1], by + s * p[0] + c * p[1], bz + p[2])

    def _ik(self, t, _q_ref):
        return ik(t[0], t[1], t[2], L.DELTA_TOOL)

    def sync_linkage(self, q):
        lp = link_poses(q, L.DELTA_TOOL)
        if lp is None:
            return
        self.eff.getField("translation").setSFVec3f(list(lp["effector"]))
        for node, (pos, rot) in zip(self.rods, lp["rods"]):
            node.getField("translation").setSFVec3f(list(pos))
            node.getField("rotation").setSFRotation(list(rot))
        for node, (pos, rot) in zip(self.springs, lp["springs"]):
            node.getField("translation").setSFVec3f(list(pos))
            node.getField("rotation").setSFRotation(list(rot))

    def set_vac(self, on):
        if self.vac_led is not None:
            self.vac_led.setSFColor([0.08, 0.55, 1.0] if on else [0.0, 0.0, 0.0])

    def plan(self, m):
        pick, place = self.to_base(m["pick"]), self.to_base(m["place"])
        home = self.to_base(L.DELTA_HOME_TCP)
        clear = L.DELTA_CLEAR_Z - self.base[2]
        up_pick = (pick[0], pick[1], clear)
        up_place = (place[0], place[1], clear)
        jid, part = m["id"], m["part"]

        def grip():
            self.carrier.grasp([part])
            self.set_vac(True)

        def release():
            def settle(n):
                n.getField("translation").setSFVec3f([m["place"][0], m["place"][1], m["place"][2] - L.PART_H / 2])
                n.getField("rotation").setSFRotation([0, 0, 1, 0])
            names = self.carrier.release(settle)
            self.set_vac(False)
            self.send(evt="placed", id=jid, part=names[0] if names else part)

        def done():
            self.job = None
            self.send(evt="done", id=jid)

        self.job = jid
        self.ex.load([
            ("j", up_pick), ("l", pick, DOWN_SPEED), ("a", grip, 0.08),
            ("l", up_pick, DOWN_SPEED), ("a", lambda: self.send(evt="picked", id=jid), 0.0),
            ("j", up_place), ("l", place, DOWN_SPEED), ("a", release, 0.08),
            ("l", up_place, DOWN_SPEED),
            ("j", home), ("a", done, 0.0),
        ], self.ex.tcp)

    def poll(self):
        while self.rx.getQueueLength() > 0:
            m = json.loads(self.rx.getString())
            self.rx.nextPacket()
            c = m.get("cmd")
            if c == "hold":
                self.ex.hold = True
            elif c == "release_hold":
                self.ex.hold = False
            elif c == "speed":
                self.ex.override = max(0.05, min(1.0, float(m["value"])))
            elif c == "pick_place" and self.job is None:
                self.plan(m)

    def fk_error(self):
        """Worst error across TCP FK vs simulator, all 3 ODE HingeJoint elbows, and 3 forearm loop closures."""
        for _ in range(30):
            q_s = [s.getValue() for s in self.sensors]
            self.sync_linkage(q_s)
            self.step(self.dt)
        q = [s.getValue() for s in self.sensors]
        self.sync_linkage(q)
        self.step(self.dt)
        tcp_b = fk(q, L.DELTA_TOOL)
        err = math.dist(self.to_world(tcp_b), self.carrier.tcp.getPosition())
        P_b = (tcp_b[0], tcp_b[1], tcp_b[2] + L.DELTA_TOOL)
        for i in range(3):
            sim_elbow = self.elbows[i].getPosition()
            ana_elbow = self.to_world(elbow_pos(i, q[i]))
            err = max(err, math.dist(sim_elbow, ana_elbow))
            J_w = self.to_world((P_b[0] + EE_R * U[i][0], P_b[1] + EE_R * U[i][1], P_b[2]))
            err = max(err, abs(math.dist(sim_elbow, J_w) - L2))
        return err

    def run(self):
        self.step(self.dt)
        home = self.to_base(L.DELTA_HOME_TCP)
        q_home = self._ik(home, None)
        q0 = [s.getValue() for s in self.sensors]
        self.sync_linkage(q0)
        self.ex = Executor(self._ik, q0, JOINT_SPEED, min_t=0.25, min_lin_t=0.18)
        self.ex.load([("q", q_home, home)], None)
        ready = False
        while self.step(self.dt) != -1:
            q_meas = [s.getValue() for s in self.sensors]
            self.sync_linkage(q_meas)
            self.poll()
            q = self.ex.update(self.dt / 1000.0)
            if self.ex.error:
                self.send(evt="error", msg=self.ex.error)
                self.ex.error = None
            for mtr, v in zip(self.motors, q):
                mtr.setPosition(v)
            self.carrier.update()
            if not ready and not self.ex.busy():
                ready = True
                self.send(evt="ready", fk_err=self.fk_error())


Delta().run()
