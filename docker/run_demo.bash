#!/usr/bin/env bash
#### Headless RoboTrace demo (record -> verify -> replay) inside the replication image.
#### 1. Starts a MongoDB Community server (mongod 4.4) and roscore, loads docker/demo_params.yaml
####    (copy of robo_trace/cfg/cfg_exp_a.yaml: marshalling + SHA-256 hash chain + RSA signature for
####    all topics; partial AES-256-CBC encryption of image data on topics matching image_raw).
#### 2. Starts `rosrun robo_trace record` on four synthetic topics and check_recording.py, which
####    keeps the raw ROS bytes of every published message.
#### 3. Publishes DEMO_DURATION seconds of camera / point cloud / IMU / TF data, stops the recorder
####    (SIGINT, flushes the batch persistors), then check_recording.py verifies the database,
####    replays it with `rosrun robo_trace play` and prints `[demo] RESULT: PASS|FAIL`.
#### Environment: DEMO_DURATION [20] seconds, DEMO_OUT [new mktemp -d directory].
set -u

DURATION="${DEMO_DURATION:-20}"
OUT="${DEMO_OUT:-$(mktemp -d)}"
DEMO_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
TOPICS=(/camera/image_raw /scan_cloud /imu /tf)
mkdir -p "${OUT}/db"

# shellcheck disable=SC1091
source /ws/devel/setup.bash

PIDS=()
cleanup() {
    for pid in "${PIDS[@]}"; do
        kill -INT "${pid}" 2>/dev/null
    done
    sleep 1
    for pid in "${PIDS[@]}"; do
        kill -KILL "${pid}" 2>/dev/null
    done
}
trap cleanup EXIT

echo "[demo] output directory: ${OUT}"
mongod --dbpath "${OUT}/db" --bind_ip 127.0.0.1 --port 27017 --nounixsocket \
    > "${OUT}/mongod.log" 2>&1 &
PIDS+=($!)
roscore > "${OUT}/roscore.log" 2>&1 &
PIDS+=($!)

for _ in $(seq 1 60); do
    if rosparam list > /dev/null 2>&1 && \
       python3 -c "import pymongo; pymongo.MongoClient(serverSelectionTimeoutMS=500).server_info()" > /dev/null 2>&1; then
        break
    fi
    sleep 0.5
done
echo "[demo] $(mongod --version | head -1) and roscore are up"

rosparam load "${DEMO_DIR}/demo_params.yaml"
# RSA demo key pair: taken from upstream's cfg_exp_a.yaml (the paper's config) instead of
# keeping a second copy of the private key in docker/.
UPSTREAM_CFG="${UPSTREAM_CFG:-/ws/src/robo_trace/robo_trace/cfg/cfg_exp_a.yaml}"
KEYS_YAML="$(mktemp --suffix=.yaml)"
python3 - "${UPSTREAM_CFG}" "${KEYS_YAML}" <<'PY'
import sys, yaml
cfg = yaml.safe_load(open(sys.argv[1]))
keys = cfg["robo_trace"]["plugins"]["RoboTraceOpenSSLPlugin"]["openssl_keys"]
yaml.safe_dump({"robo_trace": {"plugins": {"RoboTraceOpenSSLPlugin": {"openssl_keys": keys}}}},
               open(sys.argv[2], "w"))
PY
rosparam load "${KEYS_YAML}"
rm -f "${KEYS_YAML}"

TOPIC_ARGS=()
for t in "${TOPICS[@]}"; do
    TOPIC_ARGS+=(--topic "${t}")   # --topic takes one value (boost::program_options)
done
rosrun robo_trace record --db_name robo_trace_demo --db_timeout 5000 "${TOPIC_ARGS[@]}" \
    > "${OUT}/record.log" 2>&1 &
RECORD_PID=$!
PIDS+=("${RECORD_PID}")

python "${DEMO_DIR}/check_recording.py" --db robo_trace_demo --out "${OUT}" \
    --counts "${OUT}/published.json" --done "${OUT}/recorder_stopped" --topics "${TOPICS[@]}" &
CHECK_PID=$!

python "${DEMO_DIR}/synthetic_publisher.py" --duration "${DURATION}" --counts "${OUT}/published.json" \
    > "${OUT}/publisher.log" 2>&1
echo "[demo] publisher finished: $(cat "${OUT}/published.json")"

sleep 2
kill -INT "${RECORD_PID}"
for _ in $(seq 1 120); do
    kill -0 "${RECORD_PID}" 2>/dev/null || break
    sleep 0.5
done
echo "[demo] recorder stopped (log: ${OUT}/record.log)"
touch "${OUT}/recorder_stopped"

wait "${CHECK_PID}"
STATUS=$?
exit "${STATUS}"
