#!/usr/bin/env bash
# Dijalankan rice-vision.service saat boot. Bisa juga dijalankan manual untuk uji:
#   rice-vision-start /etc/default/rice-vision
set -eo pipefail
ENV_FILE="${1:-/etc/default/rice-vision}"
[ -r "$ENV_FILE" ] || { echo "[rice-vision] $ENV_FILE tidak ada"; exit 1; }
set -a; . "$ENV_FILE"; set +a
log() { echo "[rice-vision] $*"; }

wait_for() {  # wait_for <deskripsi> <perintah...>
    local what="$1"; shift
    for _ in $(seq 1 "${RV_WAIT_MAX_S:-90}"); do
        "$@" >/dev/null 2>&1 && { log "$what: siap"; return 0; }
        sleep 1
    done
    log "$what: belum siap setelah ${RV_WAIT_MAX_S:-90} s, tetap lanjut"
}

if [ -n "${RV_EDGE_PORT:-}" ]; then
    wait_for "broker edge 127.0.0.1:$RV_EDGE_PORT" bash -c "exec 3<>/dev/tcp/127.0.0.1/$RV_EDGE_PORT"
fi
if [ -n "${RV_WAIT_IFACE:-}" ]; then
    wait_for "antarmuka $RV_WAIT_IFACE" bash -c "ip -4 addr show $RV_WAIT_IFACE | grep -q inet"
fi

for f in "/opt/ros/$ROS_DISTRO/setup.bash" "$RV_WS/install/setup.bash"; do
    [ -r "$f" ] || { log "$f tidak ada — cek ROS_DISTRO/RV_WS di $ENV_FILE (sudah colcon build?)"; exit 1; }
done
[ -z "${RV_VENV:-}" ] || [ -r "$RV_VENV/bin/activate" ] || { log "venv $RV_VENV tidak ada"; exit 1; }

# setup.bash ROS tidak tahan 'set -u'
. "/opt/ros/$ROS_DISTRO/setup.bash"
[ -n "${RV_VENV:-}" ] && . "$RV_VENV/bin/activate"
. "$RV_WS/install/setup.bash"

log "ros2 launch rice_vision $RV_LAUNCH_FILE $RV_LAUNCH_ARGS"
# shellcheck disable=SC2086
exec ros2 launch rice_vision "$RV_LAUNCH_FILE" $RV_LAUNCH_ARGS
