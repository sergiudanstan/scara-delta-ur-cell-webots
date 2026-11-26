"""Cell PLC (supervisor): sequencing, safety, and the simulated process (CONV1, CONV2, cart, door, magazine refill).

CONTROL part: decisions use Webots sensors B1 (part at CONV1 stop), B5 (CONV1 accumulation full),
B2 (CONV2 drop zone occupied), B3 (part at CONV2 stop), B6 (CONV2 accumulation full), B4 (tray at station),
B7 (cart docked), the area laser scanner (operator distance) and the three robots' radio events.
PROCESS part (simulated): 3-lane primary vision belt CONV1, singulated transfer belt CONV2, pallet cart trip,
guard door swing, and magazine refill.

Keys (click the 3D view first) or the PLC robot's customData field:
  E  emergency stop (press / release)      D  open / close the guard door      R  reset
  P  send the operator to the cart opening (speed-and-separation monitoring)
  S  end-of-cycle stop / restart

controllerArgs "--smoke=<s>": scripted self-test (cycle counts across all 3 robots, FK vs simulator, safety reactions),
then quit with status 0 (pass) or 1 (fail). Used by tests/run_smoke.sh.
"""
import json
import math
import os
import sys
import time

from controller import Supervisor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "lib"))
import layout as L  # noqa: E402

N_PARTS, N_TRAYS = 56, L.MAG_COUNT + 1
CART_SPEED = 0.55
CART_AWAY_T = 3.5
SCAN_CLEAR_T = 1.5
LAMP = {"RED": "0.9 0.1 0.08", "AMBER": "1 0.6 0.05", "GREEN": "0.1 0.85 0.2"}
SENSORS = ("B1", "B5", "B2", "B3", "B6", "B4", "B7")


class PLC(Supervisor):
    def __init__(self):
        super().__init__()
        self.dt = int(self.getBasicTimeStep())
        self.sens = {}
        for n in SENSORS:
            d = self.getDevice(n)
            d.enable(self.dt)
            self.sens[n] = d
        self.tx_d = self.getDevice("to_delta")
        self.tx_s = self.getDevice("to_scara")
        self.tx_u = self.getDevice("to_ur")
        self.tx_op = self.getDevice("to_operator")
        self.rx_d = self.getDevice("from_delta")
        self.rx_s = self.getDevice("from_scara")
        self.rx_u = self.getDevice("from_ur")
        for r in (self.rx_d, self.rx_s, self.rx_u):
            r.enable(self.dt)
        self.kb = self.getKeyboard()
        self.kb.enable(self.dt)
        self.me = self.getSelf()
        self.node = {
            d: self.getFromDef(d)
            for d in (
                ["PART_%d" % i for i in range(N_PARTS)]
                + ["TRAY_%d" % i for i in range(N_TRAYS)]
                + ["CART", "DOOR", "OPERATOR"]
            )
        }
        self.lamp = {k: self.getFromDef("LAMP_" + k).getField("emissiveColor") for k in LAMP}
        vis_app = self.getFromDef("VISION_BEAM_APP")
        self.vis_beam = vis_app.getField("emissiveColor") if vis_app else None

        # process state
        self.pool = ["PART_%d" % i for i in range(N_PARTS)]
        self.belt1 = []                                                # [[DEF, x, lane_idx]] front first
        self.belt2 = []                                                # [[DEF, x]] front first
        self.feed_seq = 0
        self.last_feed = -10.0
        self.magazine = ["TRAY_%d" % i for i in range(L.MAG_COUNT)]    # bottom -> top
        self.station = {"tray": "TRAY_%d" % L.MAG_COUNT, "parts": []}
        self.cart_load = []                                            # [(tray, parts)]
        self.cart = {"state": "docked", "y": L.CART[1], "t": 0.0}
        self.door_open, self.door_angle = False, 0.0

        # control state
        self.delta = {"ready": False, "busy": False, "id": 0, "part": None, "gripped": False}
        self.scara = {"ready": False, "busy": False, "id": 0, "part": None, "gripped": False}
        self.ur = {"ready": False, "busy": False, "id": 0}
        self.estop = False
        self.fault = None
        self.cycle_stop = False
        self.scan_stop, self.scan_warn, self.scan_clear_t = False, False, 0.0
        self.held = False
        self.override = None
        self.events = []
        self.stats = {"sorted": 0, "kitted": 0, "trays": 0, "carts": 0, "errors": []}
        self.fk_check = {}
        self.smoke = None
        for a in sys.argv[1:]:
            if a.startswith("--smoke="):
                self.smoke = float(a.split("=", 1)[1])
        self.op = self.node["OPERATOR"]

    # -------------------------------------------------------------- helpers
    def log(self, msg):
        t = self.getTime()
        self.events.append("%6.1f  %s" % (t, msg))
        self.events = self.events[-8:]
        print("[PLC %6.1f] %s" % (t, msg))

    def put(self, d, p, yaw=0.0):
        n = self.node[d]
        n.getField("translation").setSFVec3f(list(p))
        n.getField("rotation").setSFRotation([0, 0, 1, yaw])

    def sees(self, name, limit=0.36):
        return self.sens[name].getValue() < limit

    def send_delta(self, **m):
        self.tx_d.send(json.dumps(m))

    def send_scara(self, **m):
        self.tx_s.send(json.dumps(m))

    def send_ur(self, **m):
        self.tx_u.send(json.dumps(m))

    # -------------------------------------------------------------- process simulation
    def run_belts(self, dt):
        run = not self.cycle_stop and self.cell_ok()
        # Primary 3-lane vision belt CONV1 -> Delta pick stop
        if run:
            limit = L.DELTA_PICK_X
            for item in self.belt1:
                if not (item[0] == self.delta["part"] and self.delta["gripped"]):
                    item[1] = min(item[1] + L.BELT1_SPEED * dt, limit)
                limit = item[1] - L.PART_GAP
            entry_free = all(x > L.SPAWN_X + L.PART_GAP for _, x, _ in self.belt1)
            if (self.getTime() - self.last_feed >= L.FEED_PERIOD and entry_free
                    and not self.sees("B5") and self.pool):
                d = self.pool.pop(0)
                # pseudo-varied lane sequence (0, 2, 1, 0, 1, 2...) across the 3 lanes
                lane = (self.feed_seq * 2 + (self.feed_seq // 3)) % len(L.CONV1_LANES)
                self.feed_seq += 1
                self.belt1.append([d, L.SPAWN_X, lane])
                self.last_feed = self.getTime()
        under_vision = False
        for d, x, lane in self.belt1:
            if abs(x - L.VISION_X) < 0.06:
                under_vision = True
            if not (d == self.delta["part"] and self.delta["gripped"]):
                dy = L.CONV1_LANES[lane]
                self.put(d, (x, L.CONV1_Y + dy, L.CONV1_Z + L.PART_H / 2))
        if self.vis_beam is not None:
            self.vis_beam.setSFColor([0.15, 0.9, 0.45] if under_vision else [0.05, 0.25, 0.45])

        # Singulated transfer belt CONV2 -> SCARA pick stop
        if run:
            limit2 = L.PICK[0]
            for item in self.belt2:
                if not (item[0] == self.scara["part"] and self.scara["gripped"]):
                    item[1] = min(item[1] + L.BELT2_SPEED * dt, limit2)
                limit2 = item[1] - L.PART_GAP
        for d, x in self.belt2:
            if not (d == self.scara["part"] and self.scara["gripped"]):
                self.put(d, (x, L.CONV2_Y, L.CONV2_Z + L.PART_H / 2))

    def run_cart(self, dt):
        c = self.cart
        moving = self.cell_ok() and not self.scan_stop
        if c["state"] == "leaving" and moving:
            c["y"] = max(L.CART_OUT[1], c["y"] - CART_SPEED * dt)
            if c["y"] <= L.CART_OUT[1]:
                c["state"], c["t"] = "away", self.getTime()
                self.unload_cart()
        elif c["state"] == "away" and self.getTime() - c["t"] > CART_AWAY_T:
            c["state"] = "returning"
            self.log("Empty cart returning")
        elif c["state"] == "returning" and moving:
            c["y"] = min(L.CART[1], c["y"] + CART_SPEED * dt)
            if c["y"] >= L.CART[1]:
                c["state"] = "docked"
                self.log("Cart docked")
        if c["state"] != "docked":
            dy = c["y"] - L.CART[1]
            self.put("CART", (L.CART[0], c["y"], 0))
            for k, (tray, parts) in enumerate(self.cart_load):
                g = L.cart_grip(k)
                self.put(tray, (g[0], g[1] + dy, g[2] - L.GRIP_H))
                for j, pd in enumerate(parts):
                    px, py = L.POCKETS[j]
                    self.put(pd, (g[0] + px, g[1] + py + dy, g[2] - L.GRIP_H + L.TRAY_FLOOR + L.PART_H / 2))

    def unload_cart(self):
        self.stats["carts"] += 1
        for k, (tray, parts) in enumerate(self.cart_load):
            for j, pd in enumerate(parts):
                self.put(pd, (-3.0 + 0.07 * j, -4.0 - 0.07 * k, -0.5))
                self.pool.append(pd)
            self.magazine.append(tray)
        self.cart_load = []
        for i, tray in enumerate(self.magazine):
            self.put(tray, (L.MAG[0], L.MAG[1], L.TABLE_Z + i * L.TRAY_H))
        self.log("Cart unloaded, magazine refilled (%d trays)" % len(self.magazine))

    def run_door(self, dt):
        tgt = 1.6 if self.door_open else 0.0
        step = 1.2 * dt
        self.door_angle += max(-step, min(step, tgt - self.door_angle))
        self.node["DOOR"].getField("rotation").setSFRotation([0, 0, 1, self.door_angle])

    # -------------------------------------------------------------- safety
    def operator_distance(self):
        p = self.op.getPosition()
        if p[1] > L.SCANNER[1]:
            return float("inf")
        return math.hypot(p[0] - L.SCANNER[0], p[1] - L.SCANNER[1])

    def cell_ok(self):
        return not self.estop and self.fault is None and not self.door_open

    def safety(self):
        if self.estop and self.fault is None:
            self.fault = "EMERGENCY STOP"
            self.log("Emergency stop pressed")
        if self.door_open and self.fault is None:
            self.fault = "GUARD DOOR OPEN"
            self.log("Guard door opened: cell stopped")
        d = self.operator_distance()
        inside_stop, inside_warn = d < L.STOP_R, d < L.WARN_R
        if inside_stop:
            if not self.scan_stop:
                self.log("Scanner protective field: all 3 robots hold (cat. 2)")
            self.scan_stop, self.scan_clear_t = True, self.getTime()
        elif self.scan_stop and self.getTime() - self.scan_clear_t > SCAN_CLEAR_T:
            self.scan_stop = False
            self.log("Protective field clear: automatic restart")
        if inside_warn != self.scan_warn:
            self.log("Scanner warning field %s" % ("entered: reduced speed" if inside_warn else "clear"))
        self.scan_warn = inside_warn
        hold = not self.cell_ok() or self.scan_stop
        if hold != self.held:
            self.held = hold
            for s in (self.send_delta, self.send_scara, self.send_ur):
                s(cmd="hold" if hold else "release_hold")
        ov = (L.UR_SLOW if self.scan_warn else 1.0, L.FAST_SLOW if self.scan_warn else 1.0)
        if ov != self.override:
            self.override = ov
            self.send_ur(cmd="speed", value=ov[0])
            self.send_scara(cmd="speed", value=ov[1])
            self.send_delta(cmd="speed", value=ov[1])
        blink = int(self.getTime() * 2) % 2 == 0
        state = {
            "RED": self.fault is not None and blink,
            "AMBER": self.fault is None and (self.scan_warn or self.scan_stop or self.cycle_stop),
            "GREEN": self.fault is None and not self.scan_stop,
        }
        for k, on in state.items():
            self.lamp[k].setSFColor([float(v) for v in LAMP[k].split()] if on else [0, 0, 0])

    def reset(self):
        if self.fault is None:
            return
        if self.estop:
            self.log("Reset refused: e-stop still pressed")
        elif self.door_open:
            self.log("Reset refused: door still open")
        else:
            self.log("Reset: %s cleared" % self.fault)
            self.fault = None

    def command(self, c):
        c = c.upper()
        if c == "E":
            self.estop = not self.estop
            if not self.estop:
                self.log("E-stop released (reset required)")
        elif c == "D":
            self.door_open = not self.door_open
            if not self.door_open:
                self.log("Guard door closed (reset required)")
        elif c == "R":
            self.reset()
        elif c == "P":
            self.tx_op.send("walk")
            self.log("Operator walks to the cart opening")
        elif c == "S":
            self.cycle_stop = not self.cycle_stop
            self.log("End-of-cycle stop" if self.cycle_stop else "Cycle restarted")

    # -------------------------------------------------------------- robot events
    def on_delta(self, m):
        e = m["evt"]
        if e == "ready":
            self.delta["ready"] = True
            self.fk_check["delta"] = m["fk_err"]
            self.log("Delta ready (FK/loop vs simulator %.2f mm)" % (m["fk_err"] * 1000))
        elif e == "picked":
            self.belt1 = [it for it in self.belt1 if it[0] != self.delta["part"]]
        elif e == "placed":
            self.belt2.append([m["part"], L.DELTA_DROP[0]])
            self.belt2.sort(key=lambda it: -it[1])   # keep front-most (+x) first
            self.stats["sorted"] += 1
        elif e == "done":
            self.delta["busy"] = False
            self.delta["part"] = None
            self.delta["gripped"] = False
        elif e == "error":
            self.robot_error("Delta", m["msg"])

    def on_scara(self, m):
        e = m["evt"]
        if e == "ready":
            self.scara["ready"] = True
            self.fk_check["scara"] = m["fk_err"]
            self.log("SCARA ready (FK vs simulator %.2f mm)" % (m["fk_err"] * 1000))
        elif e == "picked":
            self.belt2 = [it for it in self.belt2 if it[0] != self.scara["part"]]
        elif e == "placed":
            self.station["parts"].append(m["part"])
            self.stats["kitted"] += 1
        elif e == "done":
            self.scara["busy"] = False
            self.scara["part"] = None
            self.scara["gripped"] = False
        elif e == "error":
            self.robot_error("SCARA", m["msg"])

    def on_ur(self, m):
        e = m["evt"]
        if e == "ready":
            self.ur["ready"] = True
            self.fk_check["ur"] = m["fk_err"]
            self.log("UR5e ready (FK vs simulator %.2f mm)" % (m["fk_err"] * 1000))
        elif e == "station_free":
            self.log("Full tray lifted from station")
        elif e == "cart_loaded":
            self.cart_load.append(self.ur["job"]["full"])
            self.stats["trays"] += 1
            self.log("Tray %d/%d palletized on cart" % (len(self.cart_load), L.CART_SLOTS))
        elif e == "station_loaded":
            self.station = {"tray": self.ur["job"]["empty"], "parts": []}
        elif e == "done":
            self.ur["busy"] = False
            if len(self.cart_load) >= L.CART_SLOTS:
                self.cart["state"] = "leaving"
                self.log("Pallet cart full: leaving through scanner gate")
        elif e == "error":
            self.robot_error("UR5e", m["msg"])

    def robot_error(self, who, msg):
        self.stats["errors"].append("%s: %s" % (who, msg))
        self.log("%s error: %s" % (who, msg))
        if self.fault is None:
            self.fault = "%s FAULT" % who

    def dispatch(self):
        if not self.cell_ok() or self.cycle_stop:
            return
        dl, sc, ur = self.delta, self.scara, self.ur

        # 1. Delta: singulate multi-lane parts from CONV1 onto CONV2 whenever CONV2 drop zone & buffer are clear
        drop_clear = (not self.sees("B2", 0.20) and not self.sees("B6", 0.20)
                      and all(abs(x - L.DELTA_DROP[0]) > 1.6 * L.PART_GAP for _, x in self.belt2))
        if (dl["ready"] and not dl["busy"] and drop_clear and self.sees("B1", 0.36)
                and self.belt1 and self.belt1[0][1] >= L.DELTA_PICK_X - 1e-6):
            part, _, lane = self.belt1[0]
            dl.update(busy=True, part=part, gripped=True, id=dl["id"] + 1)
            self.send_delta(cmd="pick_place", id=dl["id"], part=part,
                            pick=list(L.delta_pick_tcp(lane)), place=list(L.DELTA_DROP))

        # 2. SCARA: kit singulated parts from CONV2 stop into the 4-pocket tray at STATION
        n_parts = len(self.station["parts"])
        tray_here = self.sees("B4", 0.30)
        if (sc["ready"] and not sc["busy"] and not ur["busy"] and tray_here
                and n_parts < L.PARTS_PER_TRAY and self.sees("B3", 0.20)
                and self.belt2 and self.belt2[0][1] >= L.PICK[0] - 1e-6):
            part = self.belt2[0][0]
            sc.update(busy=True, part=part, gripped=True, id=sc["id"] + 1)
            self.send_scara(cmd="pick_place", id=sc["id"], part=part,
                            pick=list(L.PICK), place=list(L.pocket_positions()[n_parts]))

        # 3. UR5e: palletize full tray onto outfeed cart and load fresh empty tray from magazine
        if (ur["ready"] and not ur["busy"] and not sc["busy"] and n_parts >= L.PARTS_PER_TRAY and tray_here
                and self.cart["state"] == "docked" and self.sees("B7", 0.30)
                and len(self.cart_load) < L.CART_SLOTS and self.magazine):
            k = len(self.cart_load)
            empty = self.magazine.pop()
            job = {"full": (self.station["tray"], list(self.station["parts"])), "empty": empty}
            ur.update(busy=True, id=ur["id"] + 1, job=job)
            mag_k = L.MAG_COUNT - 1 - len(self.magazine)
            self.send_ur(cmd="swap", id=ur["id"], full=[job["full"][0]] + job["full"][1],
                         station=list(L.station_grip()), cart=list(L.cart_grip(k)),
                         mag=list(L.magazine_grip(mag_k)), empty=empty)
            self.log("UR5e: tray swap %d" % ur["id"])

    # -------------------------------------------------------------- operator view
    def overlay(self):
        head = "FAULT: %s (R = reset)" % self.fault if self.fault else (
            "PROTECTIVE STOP" if self.scan_stop else "REDUCED SPEED" if self.scan_warn else "AUTOMATIC")
        self.setLabel(
            0, "Delta + Epson SCARA + UR5e cell  |  %s" % head, 0.01, 0.01, 0.07,
            0xFF5050 if self.fault else 0xFFD040 if (self.scan_stop or self.scan_warn) else 0xFFFFFF, 0,
        )
        self.setLabel(
            1, "sorted %d   kitted %d   trays %d   carts %d   |   %s" % (
                self.stats["sorted"], self.stats["kitted"], self.stats["trays"], self.stats["carts"],
                self.events[-1][8:] if self.events else "",
            ),
            0.01, 0.05, 0.06, 0xFFE070, 0,
        )
        self.setLabel(2, "keys: E e-stop  D door  R reset  P operator  S cycle stop", 0.01, 0.95, 0.05, 0xCCCCCC, 0)

    # -------------------------------------------------------------- self-test
    def smoke_script(self, t):
        plan = getattr(self, "_plan", None)
        if plan is None:
            T = self.smoke
            self._plan = plan = [
                (T * 0.52, "E"), (T * 0.52 + 3, "R"), (T * 0.52 + 4, "E"), (T * 0.52 + 5, "R"),
                (T * 0.62, "P"),
            ]
        while plan and t >= plan[0][0]:
            self.command(plan.pop(0)[1])

    def smoke_verdict(self):
        ok, why = True, []
        need = {
            "sorted": L.CART_SLOTS * L.PARTS_PER_TRAY,
            "kitted": L.CART_SLOTS * L.PARTS_PER_TRAY,
            "trays": L.CART_SLOTS,
            "carts": 1,
        }
        for k, v in need.items():
            if self.stats[k] < v:
                ok = False
                why.append("%s=%d < %d" % (k, self.stats[k], v))
        if self.stats["errors"]:
            ok = False
            why += self.stats["errors"]
        for name in ("delta", "scara", "ur"):
            if name not in self.fk_check:
                ok = False
                why.append("%s never ready" % name)
            else:
                err = self.fk_check[name]
                print("[SMOKE] FK %s vs simulator: %.2f mm" % (name, err * 1000))
                if err > 0.002:
                    ok = False
                    why.append("FK mismatch %s %.1f mm" % (name, err * 1000))
        for flag, label in [
            (getattr(self, "_saw_estop_hold", False), "e-stop did not hold the robots"),
            (getattr(self, "_saw_refused", False), "reset with e-stop pressed was not refused"),
            (getattr(self, "_saw_scan_stop", False), "scanner stop never triggered"),
            (getattr(self, "_saw_scan_resume", False), "no automatic restart after the scanner"),
        ]:
            if not flag:
                ok = False
                why.append(label)
        print("[SMOKE] stats %s" % json.dumps(self.stats))
        print("[SMOKE] %s %s" % ("PASS" if ok else "FAIL", "; ".join(why)))
        return ok

    # -------------------------------------------------------------- main loop
    def run(self):
        dt = self.dt / 1000.0
        self._wall0 = time.time()
        self.log("Cell started")
        while self.step(self.dt) != -1:
            t = self.getTime()
            k = self.kb.getKey()
            while k > 0:
                if 0 < k < 128:
                    self.command(chr(k))
                k = self.kb.getKey()
            cd = self.me.getField("customData")
            if cd.getSFString():
                for c in cd.getSFString():
                    self.command(c)
                cd.setSFString("")
            if self.smoke:
                self.smoke_script(t)
            while self.rx_d.getQueueLength() > 0:
                self.on_delta(json.loads(self.rx_d.getString()))
                self.rx_d.nextPacket()
            while self.rx_s.getQueueLength() > 0:
                self.on_scara(json.loads(self.rx_s.getString()))
                self.rx_s.nextPacket()
            while self.rx_u.getQueueLength() > 0:
                self.on_ur(json.loads(self.rx_u.getString()))
                self.rx_u.nextPacket()
            self.safety()
            if self.smoke:
                if self.estop and self.held:
                    self._saw_estop_hold = True
                if self.estop and self.events and "refused" in self.events[-1]:
                    self._saw_refused = True
                if self.scan_stop:
                    self._saw_scan_stop = True
                if getattr(self, "_saw_scan_stop", False) and not self.scan_stop and not self.held:
                    self._saw_scan_resume = True
            self.dispatch()
            self.run_belts(dt)
            self.run_cart(dt)
            self.run_door(dt)
            self.overlay()
            if self.smoke and int(t / dt) % int(15 / dt) == 0:
                print("[SMOKE] t=%.0f s  wall=%.0f s  %s  belt1=%d belt2=%d  delta=%s scara=%s ur=%s" % (
                    t, time.time() - self._wall0, json.dumps(self.stats),
                    len(self.belt1), len(self.belt2),
                    self.delta["busy"], self.scara["busy"], self.ur["busy"],
                ))
            if self.smoke and t >= self.smoke:
                ok = self.smoke_verdict()
                for _ in range(10):
                    self.step(self.dt)
                self.simulationQuit(0 if ok else 1)
                self.step(self.dt)
                break


PLC().run()
