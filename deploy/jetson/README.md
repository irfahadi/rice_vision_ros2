# Autostart rice_vision di Jetson (robot bergerak, tanpa layar)

Setelah dipasang, Jetson yang dinyalakan langsung menjalankan Collaboration Agent: tidak perlu
SSH, terminal, atau login. Laptop cukup menunggu sinyal **siap** lalu mengirim perintah.

```
Jetson dinyalakan
 └─ mosquitto (broker edge, 0.0.0.0:1883, sesi persisten)
 └─ rice-vision.service
      ├─ nvpmodel -m 0 + jetson_clocks
      ├─ tunggu broker edge + antarmuka kabel ke myAGV (eth0)
      └─ ros2 launch rice_vision experiment_mission.launch.py
           └─ sink_bridge_node menerbitkan  gh01/agent/online  (retained)
                {"ready": false, "reason": "agent_not_subscribed"}   … agent belum jalan
                {"ready": true,  "reason": "agent_listening"}        … siap menerima perintah
                {"ready": false, "reason": "bridge_offline"}         … proses mati (Last Will)
```

`ready: true` berarti sink_bridge tersambung ke broker edge **dan** collaboration_agent_node sudah
berlangganan perintah, jadi PING/INSPECT yang datang sesudahnya pasti diproses.
Layanan otomatis dijalankan ulang 5 s setelah crash (`Restart=always`).

## Isi folder

| Berkas                       | Dipasang ke                               | Fungsi                                                                  |
| ---------------------------- | ----------------------------------------- | ----------------------------------------------------------------------- |
| `install_autostart.sh`       | —                                         | pemasang sekali jalan (sudo)                                            |
| `rice-vision.service.in`     | `/etc/systemd/system/rice-vision.service` | layanan systemd                                                         |
| `start_rice_vision.sh`       | `/usr/local/bin/rice-vision-start`        | source ROS + venv + workspace, tunggu broker & eth0, lalu `ros2 launch` |
| `rice-vision.env`            | `/etc/default/rice-vision`                | konfigurasi: workspace, venv, ROS_DOMAIN_ID, CycloneDDS, argumen launch |
| `cyclonedds-lan.xml`         | `~/cyclonedds-lan.xml` (bila belum ada)   | DDS ROS 2 diikat ke kabel LAN myAGV (eth0)                              |
| `mosquitto-edge.conf`        | `/etc/mosquitto/conf.d/edge.conf`         | broker edge (sama dengan repo tesis)                                    |
| `99-wifi-powersave-off.conf` | `/etc/NetworkManager/conf.d/`             | hemat daya Wi-Fi mati                                                   |
| `cek_siap.sh`                | —                                         | cek layanan, powersave, dan sinyal siap                                 |

## Pasang (sekali, saat Jetson masih tersambung layar/SSH)

Prasyarat: workspace sudah di-build dan `ros2 launch rice_vision experiment_mission.launch.py`
berhasil dijalankan manual; `sudo apt install mosquitto mosquitto-clients`.

1. Pasang. Ganti nama koneksi Wi-Fi sesuai `nmcli -t -f NAME,TYPE connection show`:

   ```bash
   cd ~/ros2_ws/src/rice_vision_ros2
   sudo deploy/jetson/install_autostart.sh --wifi "smartgreenhouse-router"
   ```

   `--wifi` menjadikan profil Wi-Fi tersimpan di sistem (bukan di keyring pengguna). Tanpa ini,
   Jetson tanpa layar sering **tidak tersambung Wi-Fi sampai ada yang login**.

2. Periksa `/etc/default/rice-vision` (path workspace/venv, `RV_LAUNCH_ARGS`, `CYCLONEDDS_URI`):

   ```bash
   sudo nano /etc/default/rice-vision
   ```

3. Uji tanpa reboot, lalu uji dengan reboot:

   ```bash
   sudo systemctl start rice-vision
   deploy/jetson/cek_siap.sh
   sudo reboot
   ```

   Setelah reboot, dari laptop:

   ```bash
   mosquitto_sub -h 192.168.1.60 -t gh01/agent/online -v
   ```

   Harus muncul `{"ready":true,...}` sekitar 30–60 s setelah Jetson dinyalakan.

4. (Opsional, hemat RAM Jetson Nano) boot tanpa desktop:
   ```bash
   sudo systemctl set-default multi-user.target
   ```
   Kembalikan dengan `graphical.target`.

## Sehari-hari

| Perlu                                                | Perintah (di Jetson / lewat SSH)                      |
| ---------------------------------------------------- | ----------------------------------------------------- |
| lihat log langsung                                   | `journalctl -u rice-vision -f`                        |
| restart setelah ubah konfigurasi/kode                | `sudo systemctl restart rice-vision`                  |
| hentikan sementara (mis. mau jalankan launch manual) | `sudo systemctl stop rice-vision`                     |
| matikan autostart                                    | `sudo systemctl disable rice-vision`                  |
| lepas semua                                          | `sudo deploy/jetson/install_autostart.sh --uninstall` |

Setelah mengubah kode Python: `colcon build --symlink-install` (venv aktif), lalu restart layanan.

## Di laptop

`expkit.py` (repo tesis) otomatis:

- menunggu broker edge Jetson bisa dihubungi (Jetson masih boot), dan
- menunggu `gh01/agent/online` = `ready: true` sebelum setiap run (`agent_ready_timeout_s`, default
  180 s). Bila tidak siap, run **dibatalkan sebelum perintah pertama** sehingga tidak ada data rusak.

## Perbarui kode di Jetson (satu perintah)

Setelah kode baru disalin ke `~/ros2_ws/src/rice_vision_ros2`:

```bash
bash ~/ros2_ws/src/rice_vision_ros2/deploy/jetson/perbarui.sh          # robot nyata
bash ~/ros2_ws/src/rice_vision_ros2/deploy/jetson/perbarui.sh --sim    # P2-SIM
```

Script ini menjalankan build, memasang ulang skrip autostart (termasuk fallback DDS), mengatur `agv_sim`,
me-restart service, lalu menunggu sinyal siap.

## Uji P2 tanpa myAGV/myCobot (P2-SIM)

Executor misi yang asli (`agv_executor_node`, paket `mycobot_280_pi_scanner`) dijalankan di Jetson dengan
lengan dan basis **simulasi**: 0,15 m/s, lengan 2 s gerak + 1 s settle. Kamera dan deteksi tetap memakai frame sungguhan.

1. Sekali saja di Jetson:
   ```bash
   cd ~/ros2_ws/src && git clone https://github.com/irfahadi/mycobot_280_pi_scanner && cd .. && colcon build --packages-select mycobot_280_pi_scanner rice_vision
   ```
2. Tambahkan `agv_sim:=true` ke `RV_LAUNCH_ARGS` di `/etc/default/rice-vision` (`sudo nano`), lalu jalankan
   `sudo systemctl restart rice-vision`. Script start otomatis melewati penantian eth0 dan CycloneDDS.
3. Di laptop: `python3 expkit.py run -c expkit.json -s P2-SIM --runs 1`.
4. Untuk memantau gerak tiruan: `ros2 topic echo /agv/feedback_json`.

Hasil P2-SIM disimpan terpisah dari P2. Jangan digabung dengan data perangkat nyata.
Setelah selesai, hapus `agv_sim:=true` lalu restart service.

## Masalah umum

| Log `journalctl -u rice-vision`                                                                                   | Penyebab                                                         | Perbaikan                                                                                                                       |
| ----------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------- |
| `can't open configuration file file:///home/<user>/cyclonedds-lan.xml` lalu `rmw handle is invalid` di semua node | berkas CycloneDDS tidak ada                                      | jalankan ulang `install_autostart.sh` (memasang berkasnya), atau salin manual ke `~`                                            |
| `antarmuka eth0: belum siap` lalu `failed to create domain`                                                       | kabel myAGV belum tersambung / eth0 belum diberi IP 192.168.50.1 | sambungkan kabel dan buat koneksi statis (lihat di bawah). Dengan `RV_DDS_FALLBACK=1` layanan tetap jalan tanpa kabel           |
| `PERINGATAN: ... CYCLONEDDS_URI diabaikan`                                                                        | fallback aktif                                                   | aman untuk P1/P1-EMU (tanpa myAGV). Untuk skenario misi, pastikan peringatan ini **tidak** muncul, atau set `RV_DDS_FALLBACK=0` |

Koneksi kabel Jetson ↔ myAGV (sekali, statis, tetap aktif walau kabel dicabut lalu dipasang lagi):

```bash
sudo nmcli con add type ethernet ifname eth0 con-name lan-agv ipv4.method manual \
     ipv4.addresses 192.168.50.1/24 ipv4.never-default yes connection.autoconnect yes
```

## Catatan

- Sisi myAGV (`agv_executor_node`) juga perlu autostart agar robot siap tanpa SSH; pola layanan
  yang sama bisa dipakai di Raspberry Pi myAGV.
- `ready_topic` hanya aktif di `params_experiment.yaml`. Launch lain tidak berubah perilakunya.
- `cek_siap.sh` memakai `iw` untuk membaca status powersave (`sudo apt install iw` bila belum ada).
