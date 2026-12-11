#!/usr/bin/env bash
# Pasang autostart rice_vision di Jetson. Jalankan SEKALI dari folder repo:
#   sudo deploy/jetson/install_autostart.sh                 # pasang + aktifkan
#   sudo deploy/jetson/install_autostart.sh --wifi "<nama koneksi Wi-Fi>"
#                                                           # + Wi-Fi tersambung tanpa login
#   sudo deploy/jetson/install_autostart.sh --uninstall
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
[ "$(id -u)" -eq 0 ] || { echo "jalankan dengan sudo"; exit 1; }
RUN_USER="${SUDO_USER:-$(logname 2>/dev/null || echo root)}"
RUN_GROUP="$(id -gn "$RUN_USER")"
RUN_HOME="$(getent passwd "$RUN_USER" | cut -d: -f6)"
WIFI_CON=""

case "${1:-}" in
  --uninstall)
    systemctl disable --now rice-vision 2>/dev/null || true
    rm -f /etc/systemd/system/rice-vision.service /usr/local/bin/rice-vision-start
    systemctl daemon-reload
    echo "rice-vision dilepas. /etc/default/rice-vision, konfigurasi mosquitto dan NetworkManager dibiarkan."
    exit 0 ;;
  --wifi) WIFI_CON="${2:?nama koneksi Wi-Fi (lihat: nmcli -t -f NAME,TYPE connection show)}" ;;
  "") ;;
  *) echo "argumen tidak dikenal: $1"; exit 1 ;;
esac

echo "== pengguna layanan: $RUN_USER ($RUN_HOME)"

# 1. skrip start + konfigurasi
install -m 0755 "$HERE/start_rice_vision.sh" /usr/local/bin/rice-vision-start
if [ -e /etc/default/rice-vision ]; then
  echo "== /etc/default/rice-vision sudah ada, tidak ditimpa"
else
  sed "s#@HOME@#$RUN_HOME#g" "$HERE/rice-vision.env" > /etc/default/rice-vision
  echo "== /etc/default/rice-vision dibuat — periksa RV_WS, RV_VENV, RV_LAUNCH_ARGS"
fi

# 1b. konfigurasi CycloneDDS (DDS lewat kabel myAGV)
if [ ! -e "$RUN_HOME/cyclonedds-lan.xml" ]; then
  install -m 0644 -o "$RUN_USER" -g "$RUN_GROUP" "$HERE/cyclonedds-lan.xml" "$RUN_HOME/cyclonedds-lan.xml"
  echo "== $RUN_HOME/cyclonedds-lan.xml dipasang (antarmuka eth0, peer 192.168.50.1/.2)"
fi

# 2. broker edge
if command -v mosquitto >/dev/null; then
  install -m 0644 "$HERE/mosquitto-edge.conf" /etc/mosquitto/conf.d/edge.conf
  systemctl enable mosquitto >/dev/null 2>&1 || true
  systemctl restart mosquitto
  echo "== mosquitto edge aktif (listener 0.0.0.0:1883, sesi persisten)"
else
  echo "!! mosquitto belum terpasang: sudo apt install mosquitto mosquitto-clients, lalu ulangi"
fi

# 3. Wi-Fi: hemat daya mati (berlaku setelah reboot / reconnect)
if [ -d /etc/NetworkManager/conf.d ]; then
  install -m 0644 "$HERE/99-wifi-powersave-off.conf" /etc/NetworkManager/conf.d/
  echo "== Wi-Fi powersave dimatikan (berlaku setelah reboot)"
fi
if [ -n "$WIFI_CON" ]; then
  # Profil Wi-Fi yang disimpan per pengguna (kata sandi di keyring) baru tersambung setelah login.
  # Jadikan profil sistem supaya tersambung saat boot tanpa layar/keyboard.
  nmcli connection modify "$WIFI_CON" connection.autoconnect yes connection.permissions "" \
        802-11-wireless-security.psk-flags 0
  echo "== Wi-Fi '$WIFI_CON': autoconnect saat boot tanpa login"
fi

# 4. layanan systemd
sed -e "s#@USER@#$RUN_USER#g" -e "s#@GROUP@#$RUN_GROUP#g" -e "s#@HOME@#$RUN_HOME#g" \
    "$HERE/rice-vision.service.in" > /etc/systemd/system/rice-vision.service
systemctl daemon-reload
systemctl enable rice-vision >/dev/null
echo "== rice-vision.service aktif saat boot"

cat <<MSG

Selesai. Langkah berikut:
  sudo systemctl start rice-vision          # jalankan sekarang (atau reboot)
  journalctl -u rice-vision -f              # log langsung
  deploy/jetson/cek_siap.sh                 # tunggu agent siap
Dari laptop:  mosquitto_sub -h <IP Jetson> -t gh01/agent/online -v   -> {"ready":true,...}
MSG
