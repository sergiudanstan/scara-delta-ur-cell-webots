#!/usr/bin/env bash
# Builds site/: Webots HTML5 animation of a full cycle (Delta + SCARA + UR5e, 8 trays, cart trip, scanner stop).
#   tools/build_site.sh            (T0=0 T1=260 simulated seconds by default)
set -eu
ROOT=$(cd "$(dirname "$0")/.." && pwd)
WEBOTS=${WEBOTS:-$(command -v webots || echo /Applications/Webots.app/Contents/MacOS/webots)}
T0=${T0:-0}; T1=${T1:-260}
tmp="$ROOT/worlds/.site.wbt"
sed 's/basicTimeStep 16/basicTimeStep 40/' "$ROOT/worlds/scara_delta_ur_cell.wbt" > "$tmp"
cat >> "$tmp" <<WBT
Robot { name "animation recorder" controller "animation_recorder" supervisor TRUE
        controllerArgs [ "$ROOT/site/cell.html" "$T0" "$T1" ] }
Robot { name "media recorder" controller "media_recorder" supervisor TRUE controllerArgs [ "--keys=95:P" "--quit=1e9" ] }
WBT
rm -f "$ROOT"/site/cell.{html,css,json,w3d}
mkdir -p "$ROOT/site"
PORT_ARG=${WEBOTS_PORT:+--port=$WEBOTS_PORT}
perl -e 'alarm shift; exec @ARGV' "${SITE_TIMEOUT:-1800}" "$WEBOTS" $PORT_ARG --batch --mode=fast --minimize --stdout --stderr "$tmp" \
  > "$ROOT/site/.build.log" 2>&1 || true
rm -f "$tmp"
for f in cell.html cell.json cell.w3d; do
  [ -s "$ROOT/site/$f" ] || { echo "site/$f missing (see site/.build.log)"; exit 1; }
done
rm -f "$ROOT/site/.build.log"
python3 - "$ROOT/site/cell.html" <<'PY2'
import re, sys
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
desc = (
    "<p><strong>Clavel Delta + Epson SCARA T6 + UR5e kitting &amp; palletizing cell</strong> (Webots R2025a), "
    "one full cycle: 32 multi-lane parts singulated, 8 trays kitted, pallet cart trip, and scanner safety fields.<br><br>"
    "3-lane vision belt &rarr; overhead 3-RRR Delta singulates onto transfer belt &rarr; Epson T6-602S kits "
    "4 parts per tray &rarr; UR5e palletizes full trays (2&times;2&times;2) onto the outfeed cart and reloads empty "
    "trays from the magazine.<br>"
    "Left click: orbit &middot; right click: pan &middot; wheel: zoom &middot; bottom bar: play / scrub.</p>"
)
s = re.sub(r'<div class="description-container">.*?</div>', '<div class="description-container">' + desc + '</div>', s, flags=re.S)
s = re.sub(r"<h1>.*?</h1>", "<h1>3D animation: <strong>Delta + Epson SCARA T6 + UR5e cell</strong></h1>", s, flags=re.S)
s = re.sub(r"<title>.*?</title>", "<title>Delta + Epson SCARA T6 + UR5e cell (Webots)</title>", s, flags=re.S)
s = s.replace("<html xmlns=", "<html lang=\"en\" xmlns=")
open(p, "w", encoding="utf-8").write(s)
PY2
cat > "$ROOT/site/index.html" <<'HTML'
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta http-equiv="refresh" content="0; url=cell.html">
  <title>Delta + Epson SCARA T6 + UR5e cell (Webots)</title>
</head>
<body><p><a href="cell.html">Open the 3D animation of the Delta + SCARA + UR5e cell</a></p></body>
</html>
HTML
touch "$ROOT/site/.nojekyll"
du -sh "$ROOT/site"
