#!/usr/bin/env bash
# Cek cepat di Jetson: layanan, broker edge, dan sinyal kesiapan agent.
#   deploy/jetson/cek_siap.sh [host broker] [timeout s]
HOST="${1:-127.0.0.1}"; TO="${2:-60}"
echo "== layanan";  systemctl is-active rice-vision mosquitto | paste -sd' ' | sed 's/^/   rice-vision, mosquitto: /'
echo "== Wi-Fi powersave"; iw dev 2>/dev/null | awk '/Interface/{print $2}' | while read -r i; do
  echo "   $i: $(iw dev "$i" get power_save 2>/dev/null)"; done
echo "== menunggu gh01/agent/online ready=true di $HOST (maks $TO s)"
end=$((SECONDS + TO))
while [ $SECONDS -lt $end ]; do
  msg=$(timeout 3 mosquitto_sub -h "$HOST" -t gh01/agent/online -C 1 2>/dev/null)
  if echo "$msg" | grep -q '"ready":true'; then echo "   SIAP: $msg"; exit 0; fi
  [ -n "$msg" ] && echo "   belum: $msg"
  sleep 2
done
echo "   TIDAK SIAP. Lihat: journalctl -u rice-vision -n 80 --no-pager"; exit 1
