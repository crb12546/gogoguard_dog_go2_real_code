#!/usr/bin/env bash
set -euo pipefail

MODE=${1:-record}
SEGMENT_SECONDS=${2:-20}
RTSP_URL=${Z1PRO_RTSP_URL:-rtsp://192.168.144.108/}
OUT_DIR=${Z1PRO_OUT_DIR:-/home/unitree/go2_fastlio_ws/patrol_logs/videos}
WAIT_VALID_TIME=${Z1PRO_WAIT_VALID_TIME:-1}
WAIT_VALID_TIME_SCRIPT=${GO2_WAIT_VALID_TIME_SCRIPT:-/home/unitree/go2_fastlio_ws/scripts/wait_valid_time.sh}
TIME_WAIT_TIMEOUT=${GO2_TIME_WAIT_TIMEOUT:-180}
PIPELINE_START_TIMEOUT=${Z1PRO_PIPELINE_START_TIMEOUT:-10}

mkdir -p "$OUT_DIR"

gst_pid=""
tmp=""
gst_log=""

stop_gst() {
  local pid=$1
  if [ -z "$pid" ] || ! kill -0 "$pid" 2>/dev/null; then
    return 0
  fi

  kill -INT "$pid" 2>/dev/null || true
  for _ in 1 2 3 4 5 6 7 8 9 10; do
    if ! kill -0 "$pid" 2>/dev/null; then
      wait "$pid" 2>/dev/null || true
      return 0
    fi
    sleep 0.5
  done

  kill -TERM "$pid" 2>/dev/null || true
  sleep 2
  if kill -0 "$pid" 2>/dev/null; then
    kill -KILL "$pid" 2>/dev/null || true
  fi
  wait "$pid" 2>/dev/null || true
}

abort_record() {
  stop_gst "${gst_pid:-}"
  if [ -n "${tmp:-}" ]; then
    rm -f "$tmp"
  fi
  if [ -n "${gst_log:-}" ]; then
    rm -f "$gst_log"
  fi
  exit 130
}

wait_valid_time() {
  if [ "$WAIT_VALID_TIME" != "1" ]; then
    return 0
  fi
  if [ -x "$WAIT_VALID_TIME_SCRIPT" ]; then
    "$WAIT_VALID_TIME_SCRIPT" "$TIME_WAIT_TIMEOUT"
    return $?
  fi
  local waited=0
  local min_epoch=${GO2_MIN_VALID_EPOCH:-1704067200}
  while [ "$(date +%s)" -lt "$min_epoch" ]; do
    echo "[z1pro_capture] waiting for valid wall clock: $(date '+%Y-%m-%d %H:%M:%S %Z')" >&2
    if [ "$TIME_WAIT_TIMEOUT" -gt 0 ] && [ "$waited" -ge "$TIME_WAIT_TIMEOUT" ]; then
      echo "[z1pro_capture] valid wall clock timeout after ${waited}s" >&2
      return 75
    fi
    sleep 2
    waited=$((waited + 2))
  done
}

timestamp() {
  date +%Y%m%d_%H%M%S
}

case "$MODE" in
  record)
    if ! [[ "$SEGMENT_SECONDS" =~ ^[0-9]+$ ]] || [ "$SEGMENT_SECONDS" -le 0 ]; then
      echo "record seconds must be a positive integer" >&2
      exit 2
    fi
    if ! [[ "$PIPELINE_START_TIMEOUT" =~ ^[0-9]+$ ]] || [ "$PIPELINE_START_TIMEOUT" -le 0 ]; then
      echo "Z1PRO_PIPELINE_START_TIMEOUT must be a positive integer" >&2
      exit 2
    fi
    wait_valid_time
    ts=$(timestamp)
    out="$OUT_DIR/z1pro_${ts}_${SEGMENT_SECONDS}s.mp4"
    tmp="$OUT_DIR/.z1pro_${ts}_${SEGMENT_SECONDS}s.tmp.mp4"
    gst_log="$OUT_DIR/.z1pro_${ts}_${SEGMENT_SECONDS}s.gst.log"
    trap abort_record INT TERM
    echo "$out"
    # -m is required for the PLAYING-state gate below; -q would suppress the
    # bus messages even when -m is present. Output stays in the temporary log.
    gst-launch-1.0 -m -e \
      rtspsrc location="$RTSP_URL" protocols=tcp latency=100 \
      ! rtph264depay ! h264parse config-interval=-1 ! mp4mux faststart=true ! filesink location="$tmp" \
      >"$gst_log" 2>&1 &
    gst_pid=$!

    # Measure the requested segment from the first playable stream, not from
    # process creation. RTSP setup on the real Z-1Pro takes about 1-2 seconds;
    # counting that time produced systematically short patrol clips.
    pipeline_ready=0
    for _ in $(seq 1 $((PIPELINE_START_TIMEOUT * 10))); do
      if grep -q 'from element "pipeline0" (state-changed).*new-state=(GstState)GST_STATE_PLAYING' "$gst_log"; then
        pipeline_ready=1
        break
      fi
      if ! kill -0 "$gst_pid" 2>/dev/null; then
        wait "$gst_pid" 2>/dev/null || true
        echo "Z-1Pro pipeline exited before PLAYING" >&2
        tail -n 40 "$gst_log" >&2 || true
        rm -f "$tmp" "$gst_log"
        exit 1
      fi
      sleep 0.1
    done
    if [ "$pipeline_ready" != "1" ]; then
      echo "Z-1Pro pipeline did not reach PLAYING within ${PIPELINE_START_TIMEOUT}s" >&2
      stop_gst "$gst_pid"
      tail -n 40 "$gst_log" >&2 || true
      rm -f "$tmp" "$gst_log"
      exit 124
    fi

    sleep "$SEGMENT_SECONDS"
    stop_gst "$gst_pid"
    trap - INT TERM
    if [ -s "$tmp" ]; then
      mv "$tmp" "$out"
    fi
    rm -f "$tmp" "$gst_log"
    test -s "$out"
    ;;
  snapshot)
    wait_valid_time
    out="$OUT_DIR/z1pro_snapshot_$(timestamp).jpg"
    echo "$out"
    timeout -s INT 8 gst-launch-1.0 -q \
      rtspsrc location="$RTSP_URL" protocols=tcp latency=100 \
      ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! jpegenc \
      ! multifilesink max-files=1 location="$out" || true
    test -s "$out"
    ;;
  probe)
    python3 - <<PY
import socket
host = "192.168.144.108"
req = ("OPTIONS rtsp://%s/ RTSP/1.0\\r\\nCSeq: 1\\r\\nUser-Agent: z1pro-probe\\r\\n\\r\\n" % host).encode()
s = socket.create_connection((host, 554), timeout=5)
s.sendall(req)
print(s.recv(4096).decode(errors="replace"))
s.close()
PY
    ;;
  *)
    echo "usage: $0 [record [seconds]|snapshot|probe]" >&2
    exit 2
    ;;
esac
