#!/usr/bin/env python3
"""Builds an offline-ready interactive 3D HTML5 player in site/cell.html (+ site/index.html) from a full
260 s recorded cycle of the PLC + Delta + SCARA + UR5e simulation (zero external CDN dependencies).
When Webots is run directly outside a proxy-restricted shell, `tools/build_site.sh` can also overwrite `site/`
with Webots's native X3D/W3D player.
"""
import json
import math
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "lib"))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import layout as L  # noqa: E402
import render_docs as RD  # noqa: E402


def main():
    site = os.path.join(ROOT, "site")
    os.makedirs(site, exist_ok=True)
    raw = RD.record_snapshots(260.0)
    # Sample every 2nd snapshot (~0.48 s) for compact JSON
    sampled = raw[::2]
    frames_out = []
    for fr in sampled:
        dq = fr["dq"]
        dbx, dby, dbz, _ = L.DELTA_BASE
        tcp_b = RD.DK.fk(dq, L.DELTA_TOOL)
        pw = [round(dbx + tcp_b[0], 3), round(dby + tcp_b[1], 3), round(dbz + tcp_b[2] + L.DELTA_TOOL, 3)]
        elbows = []
        for i in range(3):
            eb = RD.DK.elbow_pos(i, dq[i])
            elbows.append([round(dbx + eb[0], 3), round(dby + eb[1], 3), round(dbz + eb[2], 3)])
        spts = [[round(v, 3) for v in p] for p in RD.scara_joint_positions(fr["sq"])]
        upts = [[round(v, 3) for v in p] for p in RD.ur_joint_positions(fr["uq"])]
        frames_out.append(dict(
            t=round(fr["t"], 2),
            de=elbows,
            dp=pw,
            sp=spts,
            up=upts,
            pts=[[pid % 3, round(p[0], 3), round(p[1], 3), round(p[2], 3)] for pid, p in fr["parts"]],
            trs=[[round(p[0], 3), round(p[1], 3), round(p[2], 3)] for p in fr["trays"]],
            ct=[round(fr["cart"][0], 3), round(fr["cart"][1], 3)],
            op=[round(fr["op"][0], 3), round(fr["op"][1], 3)],
            st=fr["status"],
            cn=fr["counters"],
        ))

    meta = dict(
        delta_base=list(L.DELTA_BASE[:3]),
        delta_r=L.DELTA_R,
        delta_ee_r=L.DELTA_EE_R,
        delta_tool=L.DELTA_TOOL,
        portal=[L.PORTAL_HX, L.PORTAL_HY, L.PORTAL_TOP_Z],
        conv1=[L.CONV1_X0, L.CONV1_X1, L.CONV1_Y, L.CONV1_Z, L.CONV1_W],
        conv2=[L.CONV2_X0, L.CONV2_X1, L.CONV2_Y, L.CONV2_Z, L.CONV2_W],
        table=[L.TABLE_X0, L.TABLE_X1, L.TABLE_Y0, L.TABLE_Y1, L.TABLE_Z],
        fence=list(L.FENCE),
        gate=list(L.GATE),
        scanner=list(L.SCANNER) + [L.WARN_R, L.STOP_R],
        tray=[L.TRAY_L, L.TRAY_W, L.TRAY_H],
        cart_top=L.CART_TOP,
    )
    data_js = json.dumps(dict(meta=meta, frames=frames_out), separators=(",", ":"))
    with open(os.path.join(site, "cell.json"), "w", encoding="utf-8") as fh:
        fh.write(data_js)

    html = f"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <title>Delta + Epson SCARA T6 + UR5e cell (3D Animation)</title>
  <style>
    * {{ box-sizing: border-box; margin: 0; padding: 0; }}
    body {{ background: #13171d; color: #e9ecef; font: 13px/1.45 ui-monospace, SFMono-Regular, Menlo, monospace; overflow: hidden; }}
    #c {{ width: 100vw; height: 100vh; display: block; cursor: grab; }}
    #c:active {{ cursor: grabbing; }}
    .hud {{ position: fixed; top: 14px; left: 16px; background: rgba(18,22,29,0.86); border: 1px solid #2d3542; border-radius: 8px; padding: 10px 14px; max-width: 640px; pointer-events: none; }}
    .hud h1 {{ font-size: 14px; color: #fff; margin-bottom: 4px; }}
    .hud .st {{ color: #ffd43b; font-size: 12px; }}
    .bar {{ position: fixed; bottom: 16px; left: 16px; right: 16px; background: rgba(18,22,29,0.9); border: 1px solid #2d3542; border-radius: 8px; padding: 10px 14px; display: flex; align-items: center; gap: 12px; }}
    button {{ background: #2563eb; color: #fff; border: none; border-radius: 5px; padding: 6px 12px; font: inherit; cursor: pointer; }}
    button:hover {{ background: #1d4ed8; }}
    input[type=range] {{ flex: 1; accent-color: #38bdf8; }}
  </style>
</head>
<body>
  <canvas id="c"></canvas>
  <div class="hud">
    <h1 id="hdr">Delta + Epson SCARA T6 + UR5e kitting &amp; palletizing cell</h1>
    <div class="st" id="sub">Loading cycle...</div>
    <div style="color:#94a3b8;font-size:11px;margin-top:4px">Drag: orbit &middot; Shift+drag / Right-drag: pan &middot; Wheel: zoom</div>
  </div>
  <div class="bar">
    <button id="playBtn">Pause</button>
    <span id="timeLbl" style="min-width:86px">0.0 / 260 s</span>
    <input id="scrub" type="range" min="0" max="{len(frames_out) - 1}" value="0">
  </div>
  <script>
  const DATA = {data_js};
  const M = DATA.meta, F = DATA.frames;
  const cv = document.getElementById('c'), ctx = cv.getContext('2d');
  let W = 0, H = 0, yaw = -0.95, pitch = 0.52, dist = 6.2, tx = -0.15, ty = -0.05, tz = 0.78;
  let idx = 0, playing = true, drag = null;
  function resize() {{ W = cv.width = innerWidth * devicePixelRatio; H = cv.height = innerHeight * devicePixelRatio; }}
  addEventListener('resize', resize); resize();
  cv.addEventListener('contextmenu', e => e.preventDefault());
  cv.addEventListener('pointerdown', e => {{ drag = {{ x: e.clientX, y: e.clientY, pan: e.shiftKey || e.button !== 0 }}; cv.setPointerCapture(e.pointerId); }});
  cv.addEventListener('pointermove', e => {{
    if (!drag) return;
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y; drag.x = e.clientX; drag.y = e.clientY;
    if (drag.pan) {{
      tx -= (dx * Math.cos(yaw + Math.PI/2)) * 0.005;
      ty -= (dx * Math.sin(yaw + Math.PI/2)) * 0.005;
      tz += dy * 0.005;
    }} else {{
      yaw -= dx * 0.006;
      pitch = Math.max(0.08, Math.min(1.50, pitch + dy * 0.006));
    }}
  }});
  cv.addEventListener('pointerup', () => drag = null);
  cv.addEventListener('wheel', e => {{ e.preventDefault(); dist = Math.max(2.0, Math.min(14.0, dist * (1 + e.deltaY * 0.001))); }}, {{ passive: false }});

  function proj(x, y, z) {{
    const dx = x - tx, dy = y - ty, dz = z - tz;
    const cy = Math.cos(yaw), sy = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
    const rx = -dx * sy + dy * cy;
    const ry = -dx * cy * sp - dy * sy * sp + dz * cp;
    const rz = -dx * cy * cp - dy * sy * cp - dz * sp + dist;
    if (rz < 0.2) return null;
    const f = Math.min(W, H) * 0.92 / rz;
    return [W * 0.5 + rx * f, H * 0.52 - ry * f, rz];
  }}
  function line(a, b, col, lw = 2) {{
    const p0 = proj(a[0], a[1], a[2]), p1 = proj(b[0], b[1], b[2]);
    if (!p0 || !p1) return;
    ctx.strokeStyle = col; ctx.lineWidth = lw * devicePixelRatio;
    ctx.beginPath(); ctx.moveTo(p0[0], p0[1]); ctx.lineTo(p1[0], p1[1]); ctx.stroke();
  }}
  function poly(pts, fill, stroke) {{
    const ps = pts.map(p => proj(p[0], p[1], p[2]));
    if (ps.some(p => !p)) return;
    ctx.fillStyle = fill; ctx.beginPath(); ctx.moveTo(ps[0][0], ps[0][1]);
    for (let i = 1; i < ps.length; i++) ctx.lineTo(ps[i][0], ps[i][1]);
    ctx.closePath(); ctx.fill();
    if (stroke) {{ ctx.strokeStyle = stroke; ctx.lineWidth = devicePixelRatio; ctx.stroke(); }}
  }}
  function boxTop(cx, cy, z, sx, sy, fill, stroke) {{
    const hx = sx/2, hy = sy/2;
    poly([[cx-hx,cy-hy,z],[cx+hx,cy-hy,z],[cx+hx,cy+hy,z],[cx-hx,cy+hy,z]], fill, stroke);
  }}
  function dot(x, y, z, r, col) {{
    const p = proj(x, y, z); if (!p) return;
    ctx.fillStyle = col; ctx.beginPath(); ctx.arc(p[0], p[1], Math.max(2, r * Math.min(W,H) * 0.9 / p[2]), 0, Math.PI*2); ctx.fill();
  }}

  const playBtn = document.getElementById('playBtn'), scrub = document.getElementById('scrub');
  playBtn.onclick = () => {{ playing = !playing; playBtn.textContent = playing ? 'Pause' : 'Play'; }};
  scrub.oninput = () => {{ idx = +scrub.value; playing = false; playBtn.textContent = 'Play'; }};

  const PHI = [Math.PI/2, 7*Math.PI/6, 11*Math.PI/6];
  function render(fr) {{
    ctx.fillStyle = '#13171d'; ctx.fillRect(0, 0, W, H);
    // Floor grid
    for (let x = -3; x <= 3; x += 0.5) line([x, -2.8, 0], [x, 1.5, 0], '#1e2530', 1);
    for (let y = -2.5; y <= 1.5; y += 0.5) line([-3, y, 0], [3, y, 0], '#1e2530', 1);
    // Scanner sectors
    const [sx, sy, wr, sr] = M.scanner;
    for (const [rad, col] of [[wr, 'rgba(245,183,0,0.18)'], [sr, 'rgba(229,56,59,0.26)']]) {{
      const pts = [[sx, sy, 0.004]];
      for (let i = 0; i <= 28; i++) {{ const a = Math.PI + Math.PI * i / 28; pts.push([sx + rad*Math.cos(a), sy + rad*Math.sin(a), 0.004]); }}
      poly(pts, col, null);
    }}
    // Conveyors, table, cart
    const [c1x0, c1x1, c1y, c1z, c1w] = M.conv1;
    boxTop((c1x0+c1x1)/2, c1y, c1z, c1x1-c1x0, c1w, '#2b313b', '#475569');
    const [c2x0, c2x1, c2y, c2z, c2w] = M.conv2;
    boxTop((c2x0+c2x1)/2, c2y, c2z, c2x1-c2x0, c2w, '#2b313b', '#475569');
    const [tx0, tx1, ty0, ty1, taz] = M.table;
    boxTop((tx0+tx1)/2, (ty0+ty1)/2, taz, tx1-tx0, ty1-ty0, '#47515f', '#64748b');
    boxTop(fr.ct[0], fr.ct[1], M.cart_top, 0.66, 0.50, '#334155', '#94a3b8');
    // Fence
    const [fx0, fx1, fy0, fy1] = M.fence;
    for (const [a, b] of [[[fx0,fy0],[M.gate[0],fy0]],[[M.gate[1],fy0],[fx1,fy0]],[[fx0,fy1],[fx1,fy1]],[[fx1,fy0],[fx1,fy1]],[[fx0,fy0],[fx0,fy1]]]) {{
      line([a[0],a[1],0],[b[0],b[1],0],'#facc15',2); line([a[0],a[1],2.05],[b[0],b[1],2.05],'rgba(250,204,21,0.45)',1.2);
    }}
    // Delta portal
    const [dbx, dby, dbz] = M.delta_base, [phx, phy, ptz] = M.portal;
    for (const sx_ of [-1,1]) for (const sy_ of [-1,1]) line([dbx+sx_*phx, dby+sy_*phy, 0], [dbx+sx_*phx, dby+sy_*phy, ptz], '#94a3b8', 2.6);
    for (const sy_ of [-1,1]) line([dbx-phx, dby+sy_*phy, ptz], [dbx+phx, dby+sy_*phy, ptz], '#94a3b8', 2.6);
    for (const sx_ of [-1,1]) line([dbx+sx_*phx, dby-phy, ptz], [dbx+sx_*phx, dby+phy, ptz], '#94a3b8', 2.6);
    // Trays & parts
    const [tl, tw, th] = M.tray;
    for (const tr of fr.trs) boxTop(tr[0], tr[1], tr[2] + th*0.8, tl, tw, '#1d4ed8', '#60a5fa');
    const pcols = ['#eab308', '#38bdf8', '#fb923c'];
    for (const pt of fr.pts) dot(pt[1], pt[2], pt[3], 0.024, pcols[pt[0]]);
    // Delta robot
    dot(dbx, dby, dbz + 0.06, 0.14, '#e2e8f0');
    for (let i = 0; i < 3; i++) {{
      const ca = Math.cos(PHI[i]), sa = Math.sin(PHI[i]), vx = -sa, vy = ca;
      const B = [dbx + M.delta_r*ca, dby + M.delta_r*sa, dbz], E = fr.de[i];
      const J = [fr.dp[0] + M.delta_ee_r*ca, fr.dp[1] + M.delta_ee_r*sa, fr.dp[2]];
      line(B, E, '#f8fafc', 3.5);
      for (const s of [-0.03, 0.03]) line([E[0]+s*vx, E[1]+s*vy, E[2]], [J[0]+s*vx, J[1]+s*vy, J[2]], '#38bdf8', 1.6);
    }}
    line(fr.dp, [fr.dp[0], fr.dp[1], fr.dp[2] - M.delta_tool], '#60a5fa', 3);
    // SCARA
    line(fr.sp[0], fr.sp[1], '#e2e8f0', 4); line(fr.sp[1], fr.sp[2], '#f8fafc', 5);
    line(fr.sp[2], fr.sp[3], '#f8fafc', 4.5); line(fr.sp[3], fr.sp[4], '#facc15', 2.8);
    // UR5e
    for (let i = 0; i < fr.up.length - 1; i++) {{ line(fr.up[i], fr.up[i+1], '#60a5fa', 4.2); dot(fr.up[i][0], fr.up[i][1], fr.up[i][2], 0.035, '#1e293b'); }}
    // Operator
    line([fr.op[0], fr.op[1], 0.05], [fr.op[0], fr.op[1], 1.55], '#fb923c', 5.5);
    dot(fr.op[0], fr.op[1], 1.72, 0.09, '#fde047');

    document.getElementById('hdr').textContent = fr.st || 'Delta + Epson SCARA T6 + UR5e cell';
    document.getElementById('sub').textContent = fr.cn;
    document.getElementById('timeLbl').textContent = fr.t.toFixed(1) + ' / 260 s';
    scrub.value = idx;
  }}
  let last = performance.now();
  function tick(now) {{
    if (playing && now - last > 55) {{ idx = (idx + 1) % F.length; last = now; }}
    render(F[idx]);
    requestAnimationFrame(tick);
  }}
  requestAnimationFrame(tick);
  </script>
</body>
</html>
"""
    with open(os.path.join(site, "cell.html"), "w", encoding="utf-8") as fh:
        fh.write(html)
    with open(os.path.join(site, "index.html"), "w", encoding="utf-8") as fh:
        fh.write('<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">'
                 '<meta http-equiv="refresh" content="0; url=cell.html">'
                 '<title>Delta + Epson SCARA T6 + UR5e cell</title></head>'
                 '<body><p><a href="cell.html">Open 3D animation</a></p></body></html>\n')
    open(os.path.join(site, ".nojekyll"), "w").close()
    print("built site:", sorted(os.listdir(site)))


if __name__ == "__main__":
    main()
