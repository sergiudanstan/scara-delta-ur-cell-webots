#!/usr/bin/env python3
"""Generates worlds/scara_delta_ur_cell.wbt from lib/layout.py.

Three-robot kitting & palletizing line:
  1. Primary 3-lane vision belt (CONV1) brings anodised cylindrical parts under a vision bridge to stop B1.
  2. Overhead 3-RRR Clavel Delta robot in an 80x80 extruded-aluminium portal frame singulates parts onto CONV2 (B2).
  3. Epson SCARA T6-602S picks parts at CONV2 stop B3 and kits four parts into each tray at STATION (B4).
  4. Universal Robots UR5e cobot swaps each full tray onto a 2x2x2 outfeed pallet cart (B7) and reloads an empty tray
     from the magazine (MAG). Full carts leave through the scanner-guarded south gate and return empty.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "lib"))
sys.path.insert(0, os.path.join(HERE, "..", "controllers", "delta_robot"))
import layout as L  # noqa: E402
import delta_kin as DK  # noqa: E402

OUT = os.path.join(HERE, "..", "worlds", "scara_delta_ur_cell.wbt")
R = "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/"
PROTOS = [
    R + "objects/backgrounds/protos/TexturedBackground.proto",
    R + "objects/backgrounds/protos/TexturedBackgroundLight.proto",
    R + "robots/universal_robots/protos/UR5e.proto",
    R + "humans/pedestrian/protos/Pedestrian.proto",
    "../protos/ScaraT6Cell.proto",
    "../protos/DeltaCell.proto",
]
N_PARTS = 56
N_TRAYS = L.MAG_COUNT + 1

out = []


def w(s):
    out.append(s)


def f(*v):
    return " ".join("%.5g" % x for x in v)


def app(color, rough=0.5, metal=0.0, emissive=None, transp=0.0, def_=None):
    d = "DEF %s " % def_ if def_ else ""
    e = " emissiveColor %s" % emissive if emissive else ""
    t = " transparency %g" % transp if transp else ""
    return "%sPBRAppearance { baseColor %s roughness %g metalness %g%s%s }" % (d, color, rough, metal, e, t)


ALU = app("0.78 0.80 0.83", 0.34, 0.82)
DARK = app("0.12 0.12 0.13", 0.70, 0.20)
STEEL = app("0.62 0.64 0.67", 0.28, 0.92)
CARBON = app("0.10 0.11 0.12", 0.30, 0.25)
CUP_WHITE = app("0.94 0.94 0.92", 0.52, 0.0)
YELLOW = app("0.98 0.76 0.05", 0.50)
BLACK = app("0.05 0.05 0.05", 0.60)
RUBBER = app("0.08 0.08 0.09", 0.90)
MESH = app("0.15 0.16 0.17", 0.60, 0.30, transp=0.55)
GREY = app("0.55 0.57 0.60", 0.60)
TRAY_BLUE = app("0.10 0.32 0.65", 0.55)
PART_COLORS = [
    app("0.86 0.67 0.30", 0.26, 1.0),   # anodised brass
    app("0.20 0.52 0.86", 0.30, 0.85),  # anodised cobalt
    app("0.82 0.42 0.24", 0.28, 0.92),  # anodised copper
]
CAP_APP = app("0.12 0.12 0.13", 0.48)


def box(size, a, pos=(0, 0, 0), rot=None):
    r = " rotation %s" % f(*rot) if rot else ""
    return "Pose { translation %s%s children [ Shape { appearance %s geometry Box { size %s } } ] }" % (
        f(*pos), r, a, f(*size))


def cyl(r_, h, a, pos=(0, 0, 0), rot=None, sub=24):
    r = " rotation %s" % f(*rot) if rot else ""
    return ("Pose { translation %s%s children [ Shape { appearance %s geometry Cylinder { radius %g height %g "
            "subdivision %d } } ] }" % (f(*pos), r, a, r_, h, sub))


def sph(r_, a, pos=(0, 0, 0), sub=2):
    return "Pose { translation %s children [ Shape { appearance %s geometry Sphere { radius %g subdivision %d } } ] }" % (
        f(*pos), a, r_, sub)


def group(items):
    return "Group { children [\n  %s\n] }" % "\n  ".join(items)


def bar(p0, p1, s, a):
    c = [(p0[i] + p1[i]) / 2 for i in range(3)]
    size = [max(abs(p1[i] - p0[i]), s) for i in range(3)]
    return box(size, a, c)


def look_rot(eye, tgt):
    dx, dy, dz = (tgt[i] - eye[i] for i in range(3))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    R_ = [[cy * cp, -sy, cy * sp], [sy * cp, cy, sy * sp], [-sp, 0, cp]]
    c = max(-1.0, min(1.0, (R_[0][0] + R_[1][1] + R_[2][2] - 1) / 2))
    a = math.acos(c)
    s = 2 * math.sin(a)
    return ((R_[2][1] - R_[1][2]) / s, (R_[0][2] - R_[2][0]) / s, (R_[1][0] - R_[0][1]) / s, a)


# ------------------------------------------------------------------ header
w("#VRML_SIM R2025a utf8")
for p in PROTOS:
    w('EXTERNPROTO "%s"' % p)
eye0, tgt0 = (5.6, -6.2, 3.6), (-0.20, 0.0, 0.80)
w("""WorldInfo {
  info [ "Delta + Epson SCARA T6 + UR5e kitting and palletizing cell" ]
  title "Delta + Epson SCARA T6 + UR5e cell"
  basicTimeStep 16
  contactProperties [ ContactProperties { softCFM 0.001 } ]
}
DEF VIEW Viewpoint {
  orientation %s
  position %s
  exposure 1.2
  follow "none"
}
TexturedBackground { texture "factory" luminosity 0.9 }
TexturedBackgroundLight { texture "factory" luminosity 1.1 }""" % (f(*look_rot(eye0, tgt0)), f(*eye0)))

# ------------------------------------------------------------------ floor and markings
fl = [box((16, 13, 0.02), app("0.46 0.47 0.48", 0.9), (-0.1, 0, -0.01))]
x0, x1, y0, y1 = L.FENCE
for (a, b) in [
    ((x0 - 0.1, y0 - 0.1), (x1 + 0.1, y0 - 0.1)),
    ((x0 - 0.1, y1 + 0.1), (x1 + 0.1, y1 + 0.1)),
    ((x0 - 0.1, y0 - 0.1), (x0 - 0.1, y1 + 0.1)),
    ((x1 + 0.1, y0 - 0.1), (x1 + 0.1, y1 + 0.1)),
]:
    n = int(math.dist(a, b) / 0.2)
    for i in range(n):
        t0, t1 = i / n, (i + 1) / n
        cx, cy_ = a[0] + (b[0] - a[0]) * (t0 + t1) / 2, a[1] + (b[1] - a[1]) * (t0 + t1) / 2
        horiz = abs(b[0] - a[0]) > abs(b[1] - a[1])
        size = (math.dist(a, b) / n, 0.08, 0.002) if horiz else (0.08, math.dist(a, b) / n, 0.002)
        fl.append(box(size, YELLOW if i % 2 == 0 else BLACK, (cx, cy_, 0.001)))
fl.append(box((0.9, 2.2, 0.002), app("0.1 0.3 0.75", 0.8), (L.CART[0], -1.75, 0.0012)))
fl.append(box((0.6, 6.0, 0.002), app("0.1 0.55 0.25", 0.8), (2.6, 0.0, 0.0012)))
sx, sy = L.SCANNER


def sector(r, a0, a1, a, z, n=40):
    pts = [(0, 0)] + [(r * math.cos(a0 + (a1 - a0) * i / n), r * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]
    coords = ", ".join("%.4g %.4g %.4g" % (sx + x, sy + y, z) for x, y in pts)
    idx = " ".join("0 %d %d -1" % (i, i + 1) for i in range(1, n + 1))
    return ("Shape { appearance %s geometry IndexedFaceSet { coord Coordinate { point [ %s ] } coordIndex [ %s ] "
            "solid FALSE } }" % (a, coords, idx))


fl.append(sector(L.WARN_R, math.pi, 2 * math.pi, app("1 0.8 0", 0.9, transp=0.6), 0.003))
fl.append(sector(L.STOP_R, math.pi, 2 * math.pi, app("0.9 0.1 0.05", 0.9, transp=0.5), 0.004))
w('Solid { name "floor" children [ %s ] boundingObject Plane { size 16 13 } locked TRUE }' % group(fl))

# ------------------------------------------------------------------ Delta 80x80 aluminium portal frame
pf = []
dbx, dby, dbz, _ = L.DELTA_BASE
px, py, ptz = L.PORTAL_HX, L.PORTAL_HY, L.PORTAL_TOP_Z
bm = 0.08
for sx_ in (-1, 1):
    for sy_ in (-1, 1):
        gx, gy = dbx + sx_ * px, dby + sy_ * py
        pf.append(bar((gx, gy, 0.03), (gx, gy, ptz + bm / 2), bm, ALU))
        pf.append(box((0.14, 0.14, 0.012), DARK, (gx, gy, 0.024)))
        pf.append(cyl(0.04, 0.018, RUBBER, (gx, gy, 0.009)))
        pf.append(box((0.09, bm * 0.85, 0.09), GREY, (gx - sx_ * 0.065, gy, ptz - 0.065)))
        pf.append(box((bm * 0.85, 0.09, 0.09), GREY, (gx, gy - sy_ * 0.065, ptz - 0.065)))
for sy_ in (-1, 1):
    pf.append(bar((dbx - px, dby + sy_ * py, ptz), (dbx + px, dby + sy_ * py, ptz), bm, ALU))
for sx_ in (-1, 1):
    pf.append(bar((dbx + sx_ * px, dby - py, ptz), (dbx + sx_ * px, dby + py, ptz), bm, ALU))
    # Two interior carrier beams from which the Delta housing hangs
    pf.append(bar((dbx + sx_ * 0.19, dby - py + bm / 2, ptz), (dbx + sx_ * 0.19, dby + py - bm / 2, ptz), bm, ALU))
w('Solid { name "delta portal" children [ %s ] }' % group(pf))

# ------------------------------------------------------------------ primary 3-lane vision conveyor (CONV1) + feeder + camera
cv1 = []
c1x0, c1x1, c1y, c1z, c1w = L.CONV1_X0, L.CONV1_X1, L.CONV1_Y, L.CONV1_Z, L.CONV1_W
cv1.append(box((c1x1 - c1x0, c1w, 0.012), RUBBER, ((c1x0 + c1x1) / 2, c1y, c1z - 0.006)))
for s in (-1, 1):
    cv1.append(box((c1x1 - c1x0 + 0.04, 0.022, 0.075), ALU, ((c1x0 + c1x1) / 2, c1y + s * (c1w / 2 + 0.011), c1z - 0.032)))
    gy = c1y + s * (c1w / 2 - 0.012)
    cv1.append(box((c1x1 - c1x0 - 0.08, 0.005, 0.024), STEEL, ((c1x0 + c1x1) / 2 + 0.03, gy, c1z + 0.024)))
for x in (c1x0, c1x1):
    cv1.append(cyl(0.032, c1w, STEEL, (x, c1y, c1z - 0.032), (1, 0, 0, math.pi / 2)))
for x in (c1x0 + 0.14, c1x1 - 0.14):
    for s in (-1, 1):
        cv1.append(bar((x, c1y + s * 0.11, 0.02), (x, c1y + s * 0.11, c1z - 0.06), 0.042, ALU))
        cv1.append(cyl(0.03, 0.02, RUBBER, (x, c1y + s * 0.11, 0.01)))
# End stop + drive motor + B1/B5 photo-eye housings
cv1.append(box((0.012, c1w - 0.03, 0.048), DARK, (L.DELTA_PICK_X + L.PART_R + 0.007, c1y, c1z + 0.024)))
cv1.append(cyl(0.05, 0.14, app("0.2 0.35 0.6", 0.4, 0.4), (c1x0 + 0.08, c1y + c1w / 2 + 0.09, c1z - 0.05), (1, 0, 0, math.pi / 2)))
for x in (L.DELTA_PICK_X, L.ACCU1_X):
    cv1.append(box((0.02, 0.03, 0.04), app("0.95 0.5 0.05", 0.5), (x, c1y - c1w / 2 - 0.035, c1z + 0.02)))
    cv1.append(box((0.02, 0.006, 0.03), app("0.8 0.1 0.1", 0.3), (x, c1y + c1w / 2 + 0.018, c1z + 0.02)))
# Upstream multi-lane feeder machine
cv1.append(box((0.52, 0.68, 1.32), app("0.84 0.86 0.88", 0.5), (c1x0 - 0.30, c1y, 0.66)))
cv1.append(box((0.32, 0.02, 0.42), app("0.6 0.8 0.95", 0.1, transp=0.5), (c1x0 - 0.30, c1y - 0.35, 1.00)))
cv1.append(box((0.52, 0.68, 0.04), app("0.2 0.35 0.6", 0.4, 0.4), (c1x0 - 0.30, c1y, 1.34)))
# Overhead smart-camera vision bridge on CONV1
vx = L.VISION_X
for s in (-1, 1):
    cv1.append(bar((vx, c1y + s * (c1w / 2 + 0.03), c1z - 0.04), (vx, c1y + s * (c1w / 2 + 0.03), c1z + 0.38), 0.028, ALU))
cv1.append(bar((vx, c1y - c1w / 2 - 0.03, c1z + 0.38), (vx, c1y + c1w / 2 + 0.03, c1z + 0.38), 0.032, ALU))
cv1.append(box((0.07, 0.07, 0.09), DARK, (vx, c1y, c1z + 0.32)))
cv1.append(cyl(0.026, 0.024, app("0.15 0.45 0.85", 0.3, 0.5), (vx, c1y, c1z + 0.265)))
cv1.append(box((0.004, c1w - 0.02, 0.24),
               app("0.1 0.8 0.5", 0.4, emissive="0.05 0.25 0.45", transp=0.78, def_="VISION_BEAM_APP"),
               (vx, c1y, c1z + 0.13)))
w('Solid { name "vision infeed conveyor" children [ %s ] }' % group(cv1))

# ------------------------------------------------------------------ singulated transfer conveyor (CONV2)
cv2 = []
c2x0, c2x1, c2y, c2z, c2w = L.CONV2_X0, L.CONV2_X1, L.CONV2_Y, L.CONV2_Z, L.CONV2_W
cv2.append(box((c2x1 - c2x0, c2w, 0.01), RUBBER, ((c2x0 + c2x1) / 2, c2y, c2z - 0.005)))
for s in (-1, 1):
    cv2.append(box((c2x1 - c2x0 + 0.04, 0.02, 0.07), ALU, ((c2x0 + c2x1) / 2, c2y + s * (c2w / 2 + 0.01), c2z - 0.03)))
    gy = c2y + s * (L.PART_R + 0.008)
    cv2.append(box((c2x1 - c2x0 - 0.08, 0.004, 0.02), STEEL, ((c2x0 + c2x1) / 2 + 0.02, gy, c2z + 0.024)))
for x in (c2x0, c2x1):
    cv2.append(cyl(0.03, c2w, STEEL, (x, c2y, c2z - 0.03), (1, 0, 0, math.pi / 2)))
for x in (c2x0 + 0.10, L.TABLE_X0 - 0.07):
    for s in (-1, 1):
        cv2.append(bar((x, c2y + s * 0.05, 0.02), (x, c2y + s * 0.05, c2z - 0.06), 0.04, ALU))
        cv2.append(cyl(0.03, 0.02, RUBBER, (x, c2y + s * 0.05, 0.01)))
cv2.append(box((0.012, c2w - 0.02, 0.05), DARK, (L.PICK[0] + L.PART_R + 0.006, c2y, c2z + 0.025)))
cv2.append(cyl(0.045, 0.12, app("0.2 0.35 0.6", 0.4, 0.4), (c2x0 + 0.06, c2y - c2w / 2 - 0.07, c2z - 0.05), (1, 0, 0, math.pi / 2)))
for x in (L.DELTA_DROP[0], L.ACCU2_X, L.PICK[0]):
    cv2.append(box((0.02, 0.03, 0.04), app("0.95 0.5 0.05", 0.5), (x, c2y - 0.10, c2z + 0.02)))
    cv2.append(box((0.02, 0.006, 0.03), app("0.8 0.1 0.1", 0.3), (x, c2y + 0.07, c2z + 0.02)))
w('Solid { name "transfer conveyor" children [ %s ] }' % group(cv2))

# ------------------------------------------------------------------ work table (SCARA + UR5e + station + magazine)
tb = []
tx0, tx1, ty0, ty1, tz = L.TABLE_X0, L.TABLE_X1, L.TABLE_Y0, L.TABLE_Y1, L.TABLE_Z
tb.append(box((tx1 - tx0, ty1 - ty0, 0.02), app("0.35 0.37 0.4", 0.4, 0.5), ((tx0 + tx1) / 2, (ty0 + ty1) / 2, tz - 0.01)))
for x in (tx0 + 0.04, tx1 - 0.04):
    for y in (ty0 + 0.04, ty1 - 0.04):
        tb.append(bar((x, y, 0.03), (x, y, tz - 0.02), 0.06, ALU))
        tb.append(cyl(0.035, 0.03, RUBBER, (x, y, 0.015)))
for z in (0.15, tz - 0.05):
    tb.append(bar((tx0 + 0.04, ty0 + 0.04, z), (tx1 - 0.04, ty0 + 0.04, z), 0.045, ALU))
    tb.append(bar((tx0 + 0.04, ty1 - 0.04, z), (tx1 - 0.04, ty1 - 0.04, z), 0.045, ALU))
    tb.append(bar((tx0 + 0.04, ty0 + 0.04, z), (tx0 + 0.04, ty1 - 0.04, z), 0.045, ALU))
    tb.append(bar((tx1 - 0.04, ty0 + 0.04, z), (tx1 - 0.04, ty1 - 0.04, z), 0.045, ALU))
sbx, sby, sbz, _ = L.SCARA_BASE
tb.append(box((0.3, 0.26, L.SCARA_RISER), GREY, (sbx, sby, tz + L.SCARA_RISER / 2)))
ubx, uby, _, _ = L.UR_BASE
tb.append(cyl(0.11, 0.012, DARK, (ubx, uby, tz + 0.006)))
stx, sty = L.STATION
for dx in (-1, 1):
    tb.append(box((0.01, L.TRAY_W + 0.04, 0.012), DARK, (stx + dx * (L.TRAY_L / 2 + 0.008), sty, tz + 0.006)))
mx, my = L.MAG
hmag = L.MAG_COUNT * L.TRAY_H + 0.02
for dx in (-1, 1):
    for dy in (-1, 1):
        tb.append(bar((mx + dx * (L.TRAY_L / 2 + 0.012), my + dy * (L.TRAY_W / 2 - 0.02), tz),
                      (mx + dx * (L.TRAY_L / 2 + 0.012), my + dy * (L.TRAY_W / 2 - 0.02), tz + hmag), 0.016, ALU))
w('Solid { name "work table" children [ %s ] }' % group(tb))

# ------------------------------------------------------------------ safety fence, door, tunnel, console, stack light
fz, fh = 0.1, 2.0
fe = []


def fence_run(a, b, skip=None):
    horiz = abs(b[1] - a[1]) < 1e-9
    lo, hi = (a[0], b[0]) if horiz else (a[1], b[1])
    if lo > hi:
        lo, hi = hi, lo
    cuts = [lo]
    n = max(1, round((hi - lo) / 1.0))
    cuts += [lo + (hi - lo) * i / n for i in range(1, n)] + [hi]
    if skip:
        cuts = sorted(set([c for c in cuts if not skip[0] < c < skip[1]] + [skip[0], skip[1]]))
    for c in cuts:
        x, y = (c, a[1]) if horiz else (a[0], c)
        fe.append(bar((x, y, 0), (x, y, fh + fz), 0.05, YELLOW))
        fe.append(box((0.12, 0.12, 0.008), YELLOW, (x, y, 0.004)))
    for c0, c1 in zip(cuts[:-1], cuts[1:]):
        if skip and c0 >= skip[0] - 1e-9 and c1 <= skip[1] + 1e-9:
            continue
        m = (c0 + c1) / 2
        L_ = c1 - c0 - 0.05
        if horiz:
            fe.append(box((L_, 0.01, fh - 0.1), MESH, (m, a[1], fz + (fh - 0.1) / 2)))
            fe.append(box((L_, 0.03, 0.03), YELLOW, (m, a[1], fz + fh - 0.05)))
        else:
            fe.append(box((0.01, L_, fh - 0.1), MESH, (a[0], m, fz + (fh - 0.1) / 2)))
            fe.append(box((0.03, L_, 0.03), YELLOW, (a[0], m, fz + fh - 0.05)))


dx_, dy_, dwid = L.DOOR
fence_run((x0, y0), (x1, y0), skip=L.GATE)
fence_run((x0, y1), (x1, y1), skip=(dx_ - dwid / 2, dx_ + dwid / 2))
fence_run((x1, y0), (x1, y1))
tun_half = c1w / 2 + 0.05
fence_run((x0, y0), (x0, y1), skip=(c1y - tun_half, c1y + tun_half))
# Polycarbonate ISO 13857 tunnel over CONV1 entry
fe.append(box((0.46, 0.006, 0.26), app("0.75 0.85 0.95", 0.1, transp=0.6), (x0 - 0.23, c1y - tun_half, c1z + 0.12)))
fe.append(box((0.46, 0.006, 0.26), app("0.75 0.85 0.95", 0.1, transp=0.6), (x0 - 0.23, c1y + tun_half, c1z + 0.12)))
fe.append(box((0.46, 2 * tun_half + 0.006, 0.006), app("0.75 0.85 0.95", 0.1, transp=0.6), (x0 - 0.23, c1y, c1z + 0.25)))
fe.append(box((0.01, 2 * tun_half, fh - 0.25 - c1z + fz), MESH, (x0, c1y, c1z + 0.25 + (fh + fz - c1z - 0.25) / 2)))
fe.append(box((0.04, 0.03, 0.08), app("0.9 0.85 0.1", 0.4), (dx_ + dwid / 2 + 0.04, y1 - 0.03, 1.1)))
w('Solid { name "safety fence" children [ %s ] }' % group(fe))
w('DEF DOOR Pose { translation %s children [ %s ] }' % (
    f(dx_ - dwid / 2, y1, 0),
    group([
        box((dwid - 0.04, 0.01, fh - 0.1), MESH, (dwid / 2, 0, fz + (fh - 0.1) / 2)),
        box((dwid - 0.04, 0.03, 0.03), YELLOW, (dwid / 2, 0, fz + fh - 0.05)),
        box((0.03, 0.03, fh - 0.1), YELLOW, (dwid - 0.035, 0, fz + (fh - 0.1) / 2)),
        box((0.02, 0.06, 0.15), BLACK, (dwid - 0.08, 0.03, 1.05)),
    ]),
))

sc = [
    box((0.12, 0.1, 0.12), app("0.95 0.8 0.1", 0.5), (sx, sy - 0.06, 0.2)),
    cyl(0.04, 0.05, BLACK, (sx, sy - 0.06, 0.285)),
    bar((sx, sy - 0.06, 0), (sx, sy - 0.06, 0.14), 0.04, DARK),
]
hx, hy = 1.85, 0.55
sc += [
    box((0.35, 0.3, 1.0), app("0.85 0.86 0.88", 0.5), (hx, hy, 0.5)),
    box((0.35, 0.3, 0.04), DARK, (hx, hy, 1.02)),
    box((0.02, 0.26, 0.18), app("0.05 0.1 0.15", 0.2, emissive="0.05 0.2 0.35"), (hx - 0.17, hy, 0.82)),
    cyl(0.03, 0.03, app("0.9 0.85 0.1", 0.5), (hx - 0.18, hy - 0.08, 0.62), (0, 1, 0, math.pi / 2)),
    cyl(0.022, 0.04, app("0.85 0.05 0.05", 0.4), (hx - 0.20, hy - 0.08, 0.62), (0, 1, 0, math.pi / 2)),
    cyl(0.015, 0.02, app("0.1 0.6 0.95", 0.4), (hx - 0.18, hy + 0.06, 0.62), (0, 1, 0, math.pi / 2)),
]
lx, ly = 1.85, 0.85
sc.append(bar((lx, ly, 0), (lx, ly, 2.0), 0.03, DARK))
w('Solid { name "scanner and console" children [ %s ] }' % group(sc))
lamps = []
for i, (name, col) in enumerate([("RED", "0.9 0.1 0.08"), ("AMBER", "1 0.6 0.05"), ("GREEN", "0.1 0.85 0.2")]):
    lamps.append(
        "Pose { translation %s children [ Shape { appearance DEF LAMP_%s PBRAppearance { baseColor %s roughness 0.3 "
        "transparency 0.15 emissiveColor 0 0 0 } geometry Cylinder { radius 0.04 height 0.08 } } ] }"
        % (f(lx, ly, 2.25 - i * 0.085), name, col)
    )
lamps.append(cyl(0.04, 0.04, DARK, (lx, ly, 2.02)))
w('Pose { children [ %s ] }' % ", ".join(lamps))

# ------------------------------------------------------------------ outfeed pallet cart
ct = []
cw_, cl_ = 0.66, 0.5
ct.append(box((cw_, cl_, 0.03), app("0.25 0.27 0.3", 0.5, 0.5), (0, 0, L.CART_TOP - 0.015)))
ct.append(box((cw_, cl_, 0.02), app("0.25 0.27 0.3", 0.5, 0.5), (0, 0, 0.2)))
for dx in (-1, 1):
    for dy in (-1, 1):
        ct.append(bar((dx * (cw_ / 2 - 0.02), dy * (cl_ / 2 - 0.02), 0.11),
                      (dx * (cw_ / 2 - 0.02), dy * (cl_ / 2 - 0.02), L.CART_TOP - 0.03), 0.03, STEEL))
        ct.append(cyl(0.05, 0.035, RUBBER, (dx * (cw_ / 2 - 0.06), dy * (cl_ / 2 - 0.06), 0.05), (0, 1, 0, math.pi / 2)))
        ct.append(box((0.05, 0.06, 0.04), STEEL, (dx * (cw_ / 2 - 0.06), dy * (cl_ / 2 - 0.06), 0.1)))
ct.append(bar((-cw_ / 2 + 0.05, -cl_ / 2 - 0.03, 0.95), (cw_ / 2 - 0.05, -cl_ / 2 - 0.03, 0.95), 0.03, STEEL))
for dx in (-1, 1):
    ct.append(bar((dx * (cw_ / 2 - 0.05), -cl_ / 2 - 0.03, L.CART_TOP),
                  (dx * (cw_ / 2 - 0.05), -cl_ / 2 - 0.03, 0.95), 0.025, STEEL))
w('Solid { name "cart dock" children [ %s ] }' % group([box((0.7, 0.03, 0.03), YELLOW, (L.CART[0], L.CART[1] + cl_ / 2 + 0.03, 0.015))]))
w('DEF CART Solid { translation %s name "outfeed cart" children [ %s ] boundingObject Pose { translation 0 0 0.3 '
  'children [ Box { size %s } ] } }' % (f(L.CART[0], L.CART[1], 0), group(ct), f(cw_, cl_, 0.2)))

# ------------------------------------------------------------------ Robot 1: Clavel Delta 3-RRR
d_home_b = (L.DELTA_HOME_TCP[0] - dbx, L.DELTA_HOME_TCP[1] - dby, L.DELTA_HOME_TCP[2] - dbz)
dq0 = DK.ik(d_home_b[0], d_home_b[1], d_home_b[2], L.DELTA_TOOL)
dlp = DK.link_poses(dq0, L.DELTA_TOOL)

e_half = L.DELTA_L2 / 2
rod_shapes = group([
    cyl(0.0105, L.DELTA_L2 - 0.09, CARBON),
    cyl(0.0145, 0.036, CUP_WHITE, (0, 0, -(e_half - 0.030))),
    cyl(0.0145, 0.036, CUP_WHITE, (0, 0, e_half - 0.030)),
    sph(0.018, CUP_WHITE, (0, 0, -e_half)),
    sph(0.018, CUP_WHITE, (0, 0, e_half)),
    cyl(0.013, 0.005, STEEL, (0, 0, -(e_half - DK.SPRING_OFFSET))),
    cyl(0.013, 0.005, STEEL, (0, 0, e_half - DK.SPRING_OFFSET)),
]).replace("Group {", "DEF DELTA_ROD_GEOM Group {", 1)

spr_shapes = group([
    cyl(0.0048, 2 * L.DELTA_ROD_HALF_SPAN - 0.018, STEEL, sub=14),
]).replace("Group {", "DEF DELTA_SPRING_GEOM Group {", 1)

eff_items = [
    cyl(0.072, 0.018, ALU, (0, 0, 0)),
    cyl(0.042, 0.016, STEEL, (0, 0, -0.017)),
    cyl(0.022, 0.026, ALU, (0, 0, -0.038)),
    cyl(0.032, 0.014, app("0.12 0.35 0.75", 0.35, emissive="0 0 0", def_="DELTA_VAC_APP"), (0, 0, -0.056)),
    cyl(0.018, 0.018, app("0.1 0.3 0.85", 0.6), (0, 0, -0.073)),
    cyl(0.023, 0.012, RUBBER, (0, 0, -0.088)),
    cyl(0.026, 0.008, RUBBER, (0, 0, -0.096)),
    'Receiver { name "delta_rx" channel 1 }',
    'Emitter { name "delta_tx" channel 2 }',
    'DEF DELTA_TCP Pose { translation 0 0 %g }' % (-L.DELTA_TOOL),
]
for i in range(3):
    phi_i = DK.PHI[i]
    ui, vi = DK.U[i], DK.V[i]
    cx_e, cy_e = L.DELTA_EE_R * ui[0], L.DELTA_EE_R * ui[1]
    eff_items.append(box((0.055, 0.036, 0.016), ALU, (cx_e * 0.65, cy_e * 0.65, 0), (0, 0, 1, phi_i)))
    eff_items.append(
        Pose_str := ("Pose { translation %s rotation 0 0 1 %g children [ %s, %s, %s ] }" % (
            f(cx_e, cy_e, 0), phi_i,
            cyl(0.008, 2 * L.DELTA_ROD_HALF_SPAN + 0.008, STEEL, (0, 0, 0), (1, 0, 0, math.pi / 2), sub=16),
            sph(0.0135, STEEL, (0, -L.DELTA_ROD_HALF_SPAN, 0)),
            sph(0.0135, STEEL, (0, L.DELTA_ROD_HALF_SPAN, 0)),
        ))
    )

linkage_nodes = []
rod_names = ["%d%s" % (i, s) for i in range(3) for s in ("A", "B")]
for idx, (rname, (rpos, rrot)) in enumerate(zip(rod_names, dlp["rods"])):
    linkage_nodes.append(
        "DEF DELTA_ROD_%s Pose { translation %s rotation %s children [ %s ] }"
        % (rname, f(*rpos), f(*rrot), rod_shapes if idx == 0 else "USE DELTA_ROD_GEOM")
    )
spr_names = ["%d%s" % (i, s) for i in range(3) for s in ("T", "B")]
for idx, (sname, (spos, srot)) in enumerate(zip(spr_names, dlp["springs"])):
    linkage_nodes.append(
        "DEF DELTA_SPRING_%s Pose { translation %s rotation %s children [ %s ] }"
        % (sname, f(*spos), f(*srot), spr_shapes if idx == 0 else "USE DELTA_SPRING_GEOM")
    )
linkage_nodes.append(
    "DEF DELTA_EFF Pose { translation %s children [\n  %s\n] }" % (f(*dlp["effector"]), "\n  ".join(eff_items))
)
w(
    'DeltaCell { translation %s rotation 0 0 1 %g name "Clavel Delta" controller "delta_robot" supervisor TRUE '
    'elbow0Slot [ DEF DELTA_ELBOW_0 Pose {} ] elbow1Slot [ DEF DELTA_ELBOW_1 Pose {} ] '
    'elbow2Slot [ DEF DELTA_ELBOW_2 Pose {} ] linkageSlot [\n  %s\n] }'
    % (f(dbx, dby, dbz), L.DELTA_BASE[3], "\n  ".join(linkage_nodes))
)

# ------------------------------------------------------------------ Robot 2: Epson SCARA T6-602S
handslot = (
    'handSlot [ Receiver { name "scara_rx" channel 3 } Emitter { name "scara_tx" channel 4 } '
    'Pose { children [ %s ] } DEF SCARA_TCP Pose { translation 0 0 %g } ]'
    % (
        ", ".join([
            cyl(0.012, 0.03, STEEL, (0, 0, -0.015)),
            box((0.03, 0.03, 0.012), app("0.15 0.15 0.15", 0.4), (0, 0, -0.03)),
            cyl(0.016, 0.016, app("0.1 0.3 0.85", 0.6), (0, 0, -0.044)),
            cyl(0.019, 0.004, app("0.1 0.3 0.85", 0.6), (0, 0, -0.058)),
            cyl(0.004, 0.06, app("0.1 0.5 0.9", 0.5, transp=0.3), (0.025, 0, -0.01), (0, 1, 0, 0.3)),
        ]),
        -L.SCARA_TOOL,
    )
)
w('ScaraT6Cell { translation %s rotation 0 0 1 %g name "Epson SCARA T6" controller "scara_robot" supervisor TRUE %s }'
  % (f(sbx, sby, sbz), L.SCARA_BASE[3], handslot))


# ------------------------------------------------------------------ Robot 3: Universal Robots UR5e
def finger(side):
    s = -1 if side == "l" else 1
    x0_ = s * 0.135
    return (
        'SliderJoint { jointParameters JointParameters { axis %s } device [ LinearMotor { name "finger_%s_motor" '
        'minPosition 0 maxPosition 0.02 maxVelocity 0.1 maxForce 80 } ] endPoint Solid { translation %s children [ %s ] '
        'name "finger %s" } }'
        % (
            f(-s, 0, 0), side, f(x0_, 0.12, 0),
            ", ".join([
                box((0.008, 0.09, 0.05), DARK),
                box((0.004, 0.06, 0.044), RUBBER, (-s * 0.005, 0.012, 0)),
                box((0.03, 0.02, 0.05), STEEL, (s * 0.01, -0.045, 0)),
            ]),
            side,
        )
    )


toolslot = (
    'toolSlot [ Receiver { name "ur_rx" channel 5 } Emitter { name "ur_tx" channel 6 } %s ]'
    % ", ".join([
        cyl(0.0315, 0.012, STEEL, (0, 0.006, 0), (1, 0, 0, math.pi / 2)),
        cyl(0.04, 0.03, DARK, (0, 0.027, 0), (1, 0, 0, math.pi / 2)),
        box((0.32, 0.04, 0.06), app("0.2 0.22 0.25", 0.4, 0.6), (0, 0.062, 0)),
        box((0.30, 0.012, 0.03), STEEL, (0, 0.088, 0)),
        box((0.05, 0.03, 0.04), app("0.1 0.4 0.8", 0.4), (0, 0.06, 0.05)),
        finger("l"), finger("r"),
        "DEF UR_TCP Pose { translation 0 %g 0 }" % L.UR_TOOL,
    ])
)
w('UR5e { translation %s rotation 0 0 1 %g name "UR5e" controller "ur_robot" supervisor TRUE selfCollision FALSE %s }'
  % (f(ubx, uby, L.UR_BASE[2]), L.UR_BASE[3], toolslot))

# ------------------------------------------------------------------ trays and parts (kinematic pools)
tray_children = [box((L.TRAY_L, L.TRAY_W, L.TRAY_FLOOR), TRAY_BLUE, (0, 0, L.TRAY_FLOOR / 2))]
t_ = 0.004
for s in (-1, 1):
    tray_children.append(box((t_, L.TRAY_W, L.TRAY_H), TRAY_BLUE, (s * (L.TRAY_L / 2 - t_ / 2), 0, L.TRAY_H / 2)))
    tray_children.append(box((L.TRAY_L, t_, L.TRAY_H), TRAY_BLUE, (0, s * (L.TRAY_W / 2 - t_ / 2), L.TRAY_H / 2)))
for (px_, py_) in L.POCKETS:
    tray_children.append(cyl(L.PART_R + 0.003, 0.002, app("0.05 0.15 0.35", 0.7), (px_, py_, L.TRAY_FLOOR + 0.001), sub=16))
TRAY_SHAPES = group(tray_children).replace("Group {", "DEF TRAY_GEOM Group {", 1)
for i in range(N_TRAYS):
    pos = (L.MAG[0], L.MAG[1], L.TABLE_Z + i * L.TRAY_H) if i < L.MAG_COUNT else (L.STATION[0], L.STATION[1], L.TABLE_Z)
    w('DEF TRAY_%d Solid { translation %s name "tray %d" children [ %s ] boundingObject Pose { translation 0 0 %g '
      'children [ Box { size %s } ] } }'
      % (i, f(*pos), i, TRAY_SHAPES if i == 0 else "USE TRAY_GEOM", L.TRAY_H / 2, f(L.TRAY_L, L.TRAY_W, L.TRAY_H)))

for i in range(N_PARTS):
    c_idx = i % len(PART_COLORS)
    pos = (-3.0 + 0.07 * (i % 14), -4.0 - 0.07 * (i // 14), -0.5)
    if i < len(PART_COLORS):
        geom = group([
            cyl(L.PART_R, L.PART_H, PART_COLORS[c_idx], sub=20),
            cyl(L.PART_R * 0.55, 0.002, CAP_APP, (0, 0, L.PART_H / 2 + 0.001), sub=16),
        ]).replace("Group {", "DEF PART_GEOM_%d Group {" % c_idx, 1)
    else:
        geom = "USE PART_GEOM_%d" % c_idx
    w('DEF PART_%d Solid { translation %s name "part %d" children [ %s ] boundingObject Cylinder { radius %g height %g } }'
      % (i, f(*pos), i, geom, L.PART_R, L.PART_H))


# ------------------------------------------------------------------ PLC supervisor + sensors + radios
def dsensor(name, pos, yaw):
    return ('DistanceSensor { translation %s rotation 0 0 1 %g name "%s" lookupTable [ 0 0 0, 0.5 0.5 0 ] '
            'numberOfRays 1 }' % (f(*pos), yaw, name))


plc_dev = [
    dsensor("B1", (L.DELTA_PICK_X, c1y - 0.16, c1z + 0.018), math.pi / 2),          # part at CONV1 stop (all 3 lanes)
    dsensor("B5", (L.ACCU1_X, c1y - 0.16, c1z + 0.018), math.pi / 2),               # CONV1 accumulation full
    dsensor("B2", (L.DELTA_DROP[0], c2y - 0.09, c2z + 0.018), math.pi / 2),         # CONV2 Delta drop zone
    dsensor("B3", (L.PICK[0], c2y - 0.09, c2z + 0.018), math.pi / 2),               # part at CONV2 SCARA stop
    dsensor("B6", (L.ACCU2_X, c2y - 0.09, c2z + 0.018), math.pi / 2),               # CONV2 accumulation full
    dsensor("B4", (L.STATION[0], L.STATION[1] - 0.20, L.TABLE_Z + 0.025), math.pi / 2),  # tray at STATION
    dsensor("B7", (L.CART[0] + 0.45, L.CART[1], 0.30), math.pi),                    # pallet cart docked
    'Emitter { name "to_delta" channel 1 }', 'Receiver { name "from_delta" channel 2 }',
    'Emitter { name "to_scara" channel 3 }', 'Receiver { name "from_scara" channel 4 }',
    'Emitter { name "to_ur" channel 5 }', 'Receiver { name "from_ur" channel 6 }',
    'Emitter { name "to_operator" channel 7 }',
]
w('Robot { name "cell PLC" controller "cell_plc" supervisor TRUE children [ %s ] }' % ", ".join(plc_dev))

# ------------------------------------------------------------------ walking operator
ox, oy = L.OPERATOR_HOME
w('DEF OPERATOR Pedestrian { translation %s rotation 0 0 1 %g name "operator" controller "operator" '
  'controllerArgs [ "--cell" ] shirtColor 0.95 0.45 0.05 pantsColor 0.15 0.18 0.25 '
  'bodySlot [ Receiver { name "op_rx" channel 7 } ] }' % (f(ox, oy, 1.27), math.pi))

text = "\n".join(out) + "\n"
os.makedirs(os.path.dirname(OUT), exist_ok=True)
with open(OUT, "w") as fh:
    fh.write(text)
print("wrote", os.path.abspath(OUT), len(text) // 1024, "kB")
