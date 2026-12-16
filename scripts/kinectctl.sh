#!/bin/sh
# kinectctl.sh start|stop|restart|status|calibrate|view
# Runs kinect_depthd (Azure Kinect NFOV_UNBINNED depth, 30 fps, Metal) in the
# background. Endpoint: run/kinect.sock (Unix socket, owner-only; no TCP port).
# `view [options]` is scripts/view.sh (the browser viewer); `stop` also stops the
# viewer and the colour stream if they are running.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="$ROOT/build/mac-kinect/bin"
RUN="$ROOT/run"; CAL="$ROOT/calib"
PIDF="$RUN/kinect_depthd.pid"; LOG="$RUN/kinect_depthd.log"
PY="$ROOT/venv/bin/python"
mkdir -p "$RUN" "$CAL"

running() { [ -f "$PIDF" ] && kill -0 "$(cat "$PIDF")" 2>/dev/null && ps -p "$(cat "$PIDF")" -o command= | grep -q kinect_depthd; }

calibrate() {
  if running; then echo "stop the stream first (kinectctl.sh stop)"; exit 1; fi
  echo "reading the device calibration (about 2 s of streaming)..."
  perl -e 'alarm shift; exec @ARGV' 30 "$BIN/kinect_depthd" "$CAL" --frames 30 --no-socket >"$CAL/calibrate.log" 2>&1 || { tail -5 "$CAL/calibrate.log"; exit 1; }
  "$BIN/export_tables" "$CAL/tables_builtin.bin" 2>>"$CAL/calibrate.log"
  "$PY" "$ROOT/python/make_unit_tables.py" "$CAL" >>"$CAL/calibrate.log"
  rm -f "$CAL/status.json"
  echo "per-unit tables: $CAL/tables_unit.bin"
}

case "${1:-status}" in
  start)
    if running; then echo "already running (pid $(cat "$PIDF"))"; exit 0; fi
    [ -f "$CAL/tables_unit.bin" ] || calibrate
    TABLES="${KINECT_TABLES:-$CAL/tables_unit.bin}"   # KINECT_TABLES=builtin to compare
    if [ "$TABLES" = builtin ]; then unset OPENK4A_DEPTH_TABLES; else export OPENK4A_DEPTH_TABLES="$TABLES"; fi
    rm -f "$RUN/status.json"   # no stale stats from an earlier run
    nohup "$BIN/kinect_depthd" "$RUN" --fps "${KINECT_FPS:-30}" >"$LOG" 2>&1 </dev/null &
    echo $! >"$PIDF"
    i=0; while [ $i -lt 50 ] && [ ! -S "$RUN/kinect.sock" ]; do sleep 0.1; i=$((i+1)); done
    if running && [ -S "$RUN/kinect.sock" ]; then echo "started (pid $(cat "$PIDF")), socket $RUN/kinect.sock"
    else echo "failed to start; log:"; tail -20 "$LOG"; rm -f "$PIDF"; exit 1; fi ;;
  stop)
    if [ -f "$RUN/kinect_viewer.pid" ] || [ -f "$RUN/kinect_colord.pid" ]; then
      rm -f "$RUN/view_started_depth"; sh "$ROOT/scripts/view.sh" stop
    fi
    rm -f "$RUN/view_started_depth"
    if ! running; then echo "not running"; rm -f "$PIDF"; exit 0; fi
    p=$(cat "$PIDF"); kill -TERM "$p"
    i=0; while kill -0 "$p" 2>/dev/null && [ $i -lt 50 ]; do sleep 0.1; i=$((i+1)); done
    if kill -0 "$p" 2>/dev/null; then echo "did not stop in 5 s; sending KILL"; kill -KILL "$p"; fi
    rm -f "$PIDF"; echo "stopped; device released" ;;
  restart) "$0" stop; "$0" start ;;
  status)
    if running; then echo "running (pid $(cat "$PIDF"))"; cat "$RUN/status.json" 2>/dev/null || true
    else echo "not running"; fi ;;
  calibrate) calibrate ;;
  view) shift; exec sh "$ROOT/scripts/view.sh" "$@" ;;
  *) echo "usage: $0 start|stop|restart|status|calibrate|view"; exit 2 ;;
esac
