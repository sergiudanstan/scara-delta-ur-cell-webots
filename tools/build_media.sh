#!/usr/bin/env bash
# Renders stills (JPG) and a cycle video / GIF of the 3-robot cell with Webots.
#   tools/build_media.sh shots            -> docs/*.jpg
#   tools/build_media.sh movie <t0> <t1>  -> $MEDIA_OUT/cycle.mp4 + docs/cycle.gif
set -eu
ROOT=$(cd "$(dirname "$0")/.." && pwd)
WEBOTS=${WEBOTS:-$(command -v webots || echo /Applications/Webots.app/Contents/MacOS/webots)}
MODE=${1:-shots}
tmp="$ROOT/worlds/.media.wbt"
cp "$ROOT/worlds/scara_delta_ur_cell.wbt" "$tmp"
if [ "$MODE" = shots ]; then
  OUT="$ROOT/docs"
  ARGS='"--out='"$OUT"'"
    "--shot=5.5:overview.jpg:5.6,-6.2,3.6:-0.20,0.0,0.80"
    "--shot=8.2:delta_sort.jpg:-0.15,-2.35,2.05:-1.18,0.12,0.92"
    "--shot=12.6:scara_place.jpg:1.05,-1.05,1.28:0.15,-0.02,0.80"
    "--shot=22.5:ur_swap.jpg:2.85,-2.55,2.05:0.52,-0.18,0.82"
    "--shot=25.5:ur_cart.jpg:2.95,-3.05,1.88:0.82,-0.52,0.58"
    "--shot=34.0:top.jpg:-0.25,0.0,5.20:-0.25,0.01,0.0"
    "--keys=28:P" "--shot=30.4:operator.jpg:6.8,-6.4,3.6:0.85,-0.30,0.75"'
else
  OUT=${MEDIA_OUT:-$HOME/Downloads/scara-delta-ur-cell}
  T0=${2:-3}; T1=${3:-43}
  ARGS='"--out='"$OUT"'" "--movie=cycle.mp4:'"$T0"':'"$T1"':5.4,-5.8,3.4:-0.20,0.0,0.80:2.8,-3.1,2.1:0.20,-0.12,0.80"'
fi
cat >> "$tmp" <<WBT
Robot { name "media recorder" controller "media_recorder" supervisor TRUE controllerArgs [ $ARGS ] }
WBT
mkdir -p "$OUT"
PORT_ARG=${WEBOTS_PORT:+--port=$WEBOTS_PORT}
perl -e 'alarm shift; exec @ARGV' "${MEDIA_TIMEOUT:-1500}" "$WEBOTS" $PORT_ARG --batch --mode=fast --stdout --stderr "$tmp" 2>&1 \
  | grep -E "^(shot|movie)|Traceback|Error" || true
rm -f "$tmp"
if [ "$MODE" != shots ] && [ -s "$OUT/cycle.mp4" ] && command -v ffmpeg >/dev/null 2>&1; then
  ffmpeg -y -i "$OUT/cycle.mp4" -vf "fps=10,scale=640:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=128[p];[s1][p]paletteuse=dither=bayer" "$ROOT/docs/cycle.gif" </dev/null >/dev/null 2>&1
fi
ls -lh "$OUT" "$ROOT/docs" | grep -E "jpg|png|mp4|gif" || true
