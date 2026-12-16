#!/bin/sh
# view.sh [--rgb] [--demo] [--port N] [--no-browser]   start the live viewer and open it in the browser
# view.sh stop                                          stop the viewer, the colour stream, and the depth
#                                                       stream if view.sh started it
# view.sh status
#
# Starts the depth stream if it isn't running (scripts/kinectctl.sh start), with --rgb also the colour
# camera (kinect_colord), then the viewer server (python/kinect_viewer.py, 127.0.0.1 only).
# --demo shows a synthetic scene and opens no camera. KINECT_VIEW_PORT sets the default port (8770).
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="$ROOT/build/mac-kinect/bin"
RUN="$ROOT/run"
PY="$ROOT/venv/bin/python"
VPID="$RUN/kinect_viewer.pid"; CPID="$RUN/kinect_colord.pid"; MARK="$RUN/view_started_depth"
mkdir -p "$RUN"

alive() { [ -f "$1" ] && kill -0 "$(cat "$1")" 2>/dev/null && ps -p "$(cat "$1")" -o command= | grep -q "$2"; }

stop_pid() {  # pidfile pattern name
  if alive "$1" "$2"; then
    p=$(cat "$1"); kill -TERM "$p"
    i=0; while kill -0 "$p" 2>/dev/null && [ $i -lt 50 ]; do sleep 0.1; i=$((i+1)); done
    kill -0 "$p" 2>/dev/null && kill -KILL "$p"
    echo "$3"
  fi
  rm -f "$1"
}

depth_running() { "$ROOT/scripts/kinectctl.sh" status 2>/dev/null | head -1 | grep -q '^running'; }

start_color() {
  if alive "$CPID" kinect_colord; then echo "colour stream already running (pid $(cat "$CPID"))"; return 0; fi
  [ -x "$BIN/kinect_colord" ] || sh "$ROOT/scripts/build_color.sh" >/dev/null
  rm -f "$RUN/color_status.json"
  nohup "$BIN/kinect_colord" "$RUN" --fps "${KINECT_FPS:-30}" >"$RUN/kinect_colord.log" 2>&1 </dev/null &
  echo $! >"$CPID"
  i=0
  while [ $i -lt 80 ]; do
    if ! alive "$CPID" kinect_colord; then
      echo "colour stream failed; continuing with depth and IR only:"; tail -3 "$RUN/kinect_colord.log"; rm -f "$CPID"; return 0
    fi
    if grep -q '"frames": [1-9]' "$RUN/color_status.json" 2>/dev/null; then
      echo "colour stream started (pid $(cat "$CPID")), socket $RUN/kinect_color.sock"; return 0
    fi
    sleep 0.1; i=$((i+1))
  done
  echo "colour stream started but no frames yet (camera permission? see $RUN/kinect_colord.log)"
}

case "${1:-}" in
  stop)
    stop_pid "$VPID" kinect_viewer "viewer stopped"
    stop_pid "$CPID" kinect_colord "colour stream stopped; colour camera released"
    if [ -f "$MARK" ]; then rm -f "$MARK"; "$ROOT/scripts/kinectctl.sh" stop; fi
    exit 0 ;;
  status)
    if alive "$VPID" kinect_viewer; then echo "viewer: running (pid $(cat "$VPID")), $(cat "$RUN/kinect_viewer.url" 2>/dev/null)"; else echo "viewer: not running"; fi
    if alive "$CPID" kinect_colord; then echo "colour: running (pid $(cat "$CPID"))"; cat "$RUN/color_status.json" 2>/dev/null || true; else echo "colour: not running"; fi
    echo "depth: $("$ROOT/scripts/kinectctl.sh" status | head -1)"
    exit 0 ;;
esac

RGB=0; DEMO=0; BROWSER=1; PORT="${KINECT_VIEW_PORT:-8770}"
while [ $# -gt 0 ]; do
  case "$1" in
    --rgb) RGB=1 ;;
    --demo) DEMO=1 ;;
    --no-browser) BROWSER=0 ;;
    --port) PORT="$2"; shift ;;
    *) echo "usage: $0 [--rgb] [--demo] [--port N] [--no-browser] | stop | status"; exit 2 ;;
  esac
  shift
done

if [ $DEMO = 0 ]; then
  if ! depth_running; then "$ROOT/scripts/kinectctl.sh" start; touch "$MARK"; fi
  if [ $RGB = 1 ]; then start_color; fi
fi

stop_pid "$VPID" kinect_viewer "previous viewer" >/dev/null
URL="http://127.0.0.1:$PORT/"
if curl -s -o /dev/null --max-time 2 "$URL" 2>/dev/null; then
  echo "port $PORT is already in use by another program; pick another with --port N"; exit 1
fi
ARGS="--port $PORT"; [ $DEMO = 1 ] && ARGS="$ARGS --demo"
# shellcheck disable=SC2086
nohup "$PY" "$ROOT/python/kinect_viewer.py" $ARGS >"$RUN/kinect_viewer.log" 2>&1 </dev/null &
echo $! >"$VPID"
i=0; while [ $i -lt 100 ] && ! curl -sf -o /dev/null "$URL" 2>/dev/null; do
  alive "$VPID" kinect_viewer || break; sleep 0.1; i=$((i+1)); done
if ! curl -sf -o /dev/null "$URL" 2>/dev/null; then echo "viewer failed to start; log:"; tail -20 "$RUN/kinect_viewer.log"; rm -f "$VPID"; exit 1; fi
echo "$URL" >"$RUN/kinect_viewer.url"
echo "viewer running (pid $(cat "$VPID")): $URL   (stop everything with scripts/view.sh stop)"
if [ $BROWSER = 1 ]; then open "$URL"; fi
