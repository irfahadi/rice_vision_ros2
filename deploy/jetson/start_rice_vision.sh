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
    return 1
}

if [ -n "${RV_EDGE_PORT:-}" ]; then
    wait_for "broker edge 127.0.0.1:$RV_EDGE_PORT" bash -c "exec 3<>/dev/tcp/127.0.0.1/$RV_EDGE_PORT" || true
fi
IFACE_OK=true
case " ${RV_LAUNCH_ARGS:-} " in
  *" agv_sim:=true "*)
    # myAGV/myCobot disimulasikan di Jetson ini: DDS lokal saja, kabel eth0 tidak diperlukan
    log "agv_sim:=true -> executor myAGV simulasi di Jetson; tunggu eth0 dan CYCLONEDDS_URI dilewati"
    RV_WAIT_IFACE=""; unset CYCLONEDDS_URI ;;
esac
if [ -n "${RV_WAIT_IFACE:-}" ]; then
    wait_for "antarmuka $RV_WAIT_IFACE" bash -c "ip -4 addr show $RV_WAIT_IFACE | grep -q inet" || IFACE_OK=false
fi

# DDS: konfigurasi CycloneDDS mengikat ROS 2 ke kabel LAN myAGV (eth0). Bila berkasnya tidak ada atau
# antarmukanya belum punya IP, semua node gagal ("failed to create domain"). Dengan RV_DDS_FALLBACK=1
# (default) layanan tetap jalan memakai DDS bawaan (semua antarmuka) dan menulis peringatan.
dds_fallback() {
    if [ "${RV_DDS_FALLBACK:-1}" = "1" ]; then
        log "PERINGATAN: $1 -> CYCLONEDDS_URI diabaikan, DDS lewat semua antarmuka (myAGV via kabel tidak terjamin)"
        unset CYCLONEDDS_URI
    else
        log "$1 (RV_DDS_FALLBACK=0) -> berhenti"; exit 1
    fi
}
if [ -n "${CYCLONEDDS_URI:-}" ]; then
    cfg="${CYCLONEDDS_URI#file://}"
    if [ ! -r "$cfg" ]; then
        dds_fallback "berkas $cfg tidak ada"
    elif [ -n "${RV_WAIT_IFACE:-}" ] && grep -q "name=\"$RV_WAIT_IFACE\"" "$cfg" && ! $IFACE_OK; then
        dds_fallback "antarmuka $RV_WAIT_IFACE tanpa IPv4 (kabel myAGV belum tersambung?)"
    fi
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
