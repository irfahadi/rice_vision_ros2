#!/usr/bin/env bash
# Perbarui Jetson dalam satu perintah, setelah kode rice_vision_ros2 baru disalin ke ~/ros2_ws/src:
#   bash deploy/jetson/perbarui.sh          # mode robot nyata (myAGV lewat kabel eth0)
#   bash deploy/jetson/perbarui.sh --sim    # P2-SIM: myAGV/myCobot disimulasikan di Jetson
#   bash deploy/jetson/perbarui.sh --real   # kembali ke robot nyata (hapus agv_sim:=true)
# Langkah: colcon build -> pasang ulang skrip autostart (sudo) -> atur agv_sim -> restart -> cek siap.
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
MODE="${1:-}"
ENVF=/etc/default/rice-vision
WS="$HOME/ros2_ws"
[ -r "$ENVF" ] && WS="$(. "$ENVF"; echo "${RV_WS:-$WS}")"
DISTRO="$( [ -r "$ENVF" ] && . "$ENVF"; echo "${ROS_DISTRO:-foxy}")"
VENV="$( [ -r "$ENVF" ] && . "$ENVF"; echo "${RV_VENV:-}")"
say() { echo; echo "== $*"; }

say "1/5 build ($WS)"
pkgs="rice_vision"
if [ -d "$WS/src/mycobot_280_pi_scanner" ]; then
  pkgs="$pkgs mycobot_280_pi_scanner"
elif [ "$MODE" = "--sim" ]; then
  echo "!! --sim butuh $WS/src/mycobot_280_pi_scanner. Salin/clone dulu:"
  echo "   cd $WS/src && git clone https://github.com/irfahadi/mycobot_280_pi_scanner"
  exit 1
fi
(
  set +u
  . "/opt/ros/$DISTRO/setup.bash"
  [ -n "$VENV" ] && [ -r "$VENV/bin/activate" ] && . "$VENV/bin/activate"
  cd "$WS" && colcon build --packages-select $pkgs
)

say "2/5 pasang ulang autostart (minta kata sandi sudo)"
sudo "$HERE/install_autostart.sh"

say "3/5 mode agv_sim"
cur="$(sudo bash -c ". $ENVF; echo \"\$RV_LAUNCH_ARGS\"")"
new="$(echo " $cur " | sed 's/ agv_sim:=[a-z]*//g; s/^ *//; s/ *$//')"
case "$MODE" in
  --sim)  new="$new agv_sim:=true" ;;
  --real|"") ;;
  *) echo "argumen tidak dikenal: $MODE"; exit 1 ;;
esac
if [ "$MODE" != "" ] && [ "$new" != "$cur" ]; then
  sudo sed -i "s#^RV_LAUNCH_ARGS=.*#RV_LAUNCH_ARGS=\"$new\"#" "$ENVF"
fi
echo "   RV_LAUNCH_ARGS=\"$(sudo bash -c ". $ENVF; echo \"\$RV_LAUNCH_ARGS\"")\""

say "4/5 restart rice-vision"
sudo systemctl restart rice-vision
sleep 3
sudo journalctl -u rice-vision -n 15 --no-pager | grep -E "\[rice-vision\]|ERROR|Error" || true

say "5/5 cek siap"
if bash "$HERE/cek_siap.sh" 127.0.0.1 90; then
  echo; echo "SELESAI. IP Jetson untuk portal sink (Edge broker) & expkit.json edge: $(hostname -I | awk '{print $1}')"
else
  echo; echo "Belum siap. Kirim output: journalctl -u rice-vision -n 80 --no-pager"; exit 1
fi
