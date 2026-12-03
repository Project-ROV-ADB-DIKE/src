# ADB ROV — ROS 2 Workspace

Workspace [ROS 2 Humble](https://docs.ros.org/en/humble/) untuk ROV tim
**Project ROV ADB DIKE**. Semua node berjalan di **Jetson**; PC operator hanya
mengirim perintah UDP dan menerima video.

Repo: <https://github.com/Project-ROV-ADB-DIKE/src>

## Arsitektur

```
PC operator ── JSON/UDP :5005 (joystick) / :5006 (keyboard) ──► Jetson
Jetson ── joyudp/keyboard → failsafe → control ──► MAVLink ──► Pixhawk
       ── att / depth / rolltrig / videosubmission / sauvc ──► topik /rov/*
mavlink-routerd: /dev/ttyACM0 @57600 → TCP 14550–14553
```

| Port | Dipakai | Fungsi |
|---|---|---|
| 14550 | QGroundControl | monitoring, kalibrasi |
| 14551 | `control_node` | RC override, ARM, ganti mode |
| 14552 | `depth_node` | `SCALED_PRESSURE2` |
| 14553 | `att_node` | `ATTITUDE` |

## Struktur

```
rov_msgs/      message kustom
rovros/        node Python + config/sauvc.yaml
rov_startup/   launch file
scripts/       mavrouter + pengirim UDP Windows
```

## Prasyarat dan instalasi

Ikuti dokumentasi resmi tiap komponen. Repo ini tidak menyalin ulang langkah
instalasinya.

| Komponen | Dokumentasi resmi |
|---|---|
| ROS 2 Humble | <https://docs.ros.org/en/humble/Installation.html> |
| mavlink-router | <https://github.com/mavlink-router/mavlink-router> |
| pymavlink | <https://github.com/ArduPilot/pymavlink> |
| OpenCV | <https://docs.opencv.org/4.x/d7/d9f/tutorial_linux_install.html> |
| cv_bridge | <https://github.com/ros-perception/vision_opencv> |
| pygame (PC operator) | <https://www.pygame.org/wiki/GettingStarted> |

Hardware: Jetson (Ubuntu 22.04), Pixhawk via USB `/dev/ttyACM0` @57600, kamera
USB `/dev/video0`, serta joystick/keyboard di PC operator. Pastikan user punya
akses ke `/dev/ttyACM0` (grup `dialout`).

## Build

```bash
mkdir -p ~/rovros2_ws/src && cd ~/rovros2_ws/src
git clone https://github.com/Project-ROV-ADB-DIKE/src.git .
cd ~/rovros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Menjalankan

Urutannya penting: **router dulu, baru node ROS**.

### 1. MAVLink router

```bash
cd ~/rovros2_ws/src && ./scripts/script_mavrouter.sh
```

Kalau muncul "sudah berjalan":
`sudo systemctl stop mavlink-router.service`.

### 2. Fungsi dasar ROV — keyboard / joystick

| Mode | Perintah |
|---|---|
| Keyboard | `ros2 launch rov_startup rov_keyboard.launch.py` |
| Joystick | `ros2 launch rov_startup rov_joystick.launch.py` |

Keduanya menjalankan penerima input, `failsafe_node`, `control_node`,
`att_node`, `depth_node`, dan `camera_node`. Kalau Jetson headless, comment
blok `camera_node` di launch file.

Di PC operator, sesuaikan `UDP_IP` di dalam script dengan IP Jetson:

```bash
python scripts/rov_keyboard_sendudp_windows.py   #:5006
python scripts/rov_joy_sendudp_windows.py        #:5005
```

Kontrol keyboard: `W/S` surge, `A/D` sway, `↑/↓` heave, `←/→` yaw, `J` arm,
`K` alt hold, `L` grip. Input harus dikirim terus-menerus; hilang >0,5 detik
maka ROV netral + disarm.

### 3. Trigger AUV Mission

Misi AUV tanpa link: menyelam, maju, belok 180° searah jarum jam, kembali,
berhenti.

```bash
ros2 launch rov_startup rov_videosubmission.launch.py
```

| Hal | Nilai |
|---|---|
| Trigger | roll kanan > 50° ditahan 0,4 detik |
| Abort | trigger lagi saat misi berjalan |
| Durasi | 26,5 detik (`WAIT` 4 s + 5 fase + 3 jeda + `STOP`) |
| Mode | `ALT_HOLD` saat bergerak, `MANUAL` saat diam/abort/selesai |

Fase dan durasinya ada di tabel `PHASES` pada `rov_videosubmission.py`.

Uji tanpa air (thruster dimatikan):

```bash
ros2 topic pub --once /rov/mission/trigger std_msgs/msg/Empty "{}"
ros2 topic echo /rov/control/command
```

Launch ini **tidak** menjalankan `failsafe_node`, karena sama-sama menulis ke
`/rov/control/command`.

### 4. Misi kualifikasi SAUVC

`sauvc_cam` mendeteksi gate dari gambar, `sauvc_qual` menjalankan state machine
kualifikasi:

```
ARM → DIVE → FORWARD/TRACK → PASS → U-turn → ulangi → SURFACE → DONE
```

Parameter ada di `rovros/config/sauvc.yaml`.

Simulasi Gazebo:

```bash
ros2 launch rov_startup sauvc_qual_sim.launch.py
ros2 launch rov_startup sauvc_qual_sim.launch.py show_debug:=true
```

Argumen: `world`, `model`, `use_rolltrig`, `show_debug`, `start_drivers`.

Di robot asli, jalankan node-nya manual dari root workspace. Diperlukan
publisher gambar ke `/sauvc/camera/image`:

```bash
ros2 run rovros sauvc_cam --ros-args --params-file src/rovros/config/sauvc.yaml
ros2 run rovros sauvc_qual --ros-args --params-file src/rovros/config/sauvc.yaml
```

Trigger sama: satu `Empty` ke `/rov/mission/trigger`, atau set
`auto_start: true`.

### 5. Rekam dan putar ulang gerakan

`recordmov_node` merekam `/rov/control/command` ke CSV; `replaymov_node`
mengirim ulang isinya. Yang diulang adalah perintah, bukan posisi.

```bash
ros2 run rovros recordmov_node --ros-args -p path:=$HOME/rovros2_ws/rov_runs/gate1.csv
ros2 run rovros replaymov_node --ros-args -p path:=$HOME/rovros2_ws/rov_runs/gate1.csv
```

| Parameter | Node | Arti |
|---|---|---|
| `path` | keduanya | lokasi CSV, folder dibuat otomatis |
| `overwrite` | `recordmov_node` | `false` menolak menimpa file lama |
| `speed` | `replaymov_node` | pengali waktu, default `1.0` |
| `loop` | `replaymov_node` | putar terus, default `false` |

Saat replay, `failsafe_node` **jangan** dijalankan karena sama-sama menulis ke
`/rov/control/command`. Cukup `control_node`, `att_node`, `depth_node`.

CSV berisi `t, surge, sway, heave, roll, pitch, yaw, grip, arm, alt_hold`,
satu baris per pesan (±50 baris/detik); `arm` dan `alt_hold` bernilai `0`/`1`.
Replay mengirim netral + disarm di akhir, dan Ctrl+C membuat `control_node`
disarm dalam 0,5 detik. Simpan rekaman di `~/rovros2_ws/rov_runs/`, bukan di
`src`.

## Node dan topik

| Node | Fungsi | Subscribe | Publish |
|---|---|---|---|
| `control_node` | command → MAVLink | `/rov/control/command` | MAVLink :14551 |
| `att_node` | attitude | MAVLink :14553 | `/rov/sensor/attitude` |
| `depth_node` | kedalaman | MAVLink :14552 | `/rov/sensor/depth` |
| `joyudp_node` | input joystick | UDP :5005 | `/rov/input/joystick` |
| `keyboard_node` | input keyboard | UDP :5006 | `/rov/input/keyboard` |
| `failsafe_node` | gabung input + watchdog | kedua input | `/rov/control/command` |
| `camera_node` | preview kamera | kamera V4L2 | jendela OpenCV |
| `recordmov_node` | rekam command ke CSV | `/rov/control/command` | CSV |
| `replaymov_node` | putar ulang CSV | – | `/rov/control/command` |
| `rolltrig_node` | trigger roll | `/rov/sensor/attitude` | `/rov/mission/trigger` |
| `videosubmission_node` | misi AUV | `/rov/mission/trigger` | `/rov/control/command` |
| `sauvc_cam` | deteksi gate | `/sauvc/camera/image` | `/sauvc/detection`, `/sauvc/debug` |
| `sauvc_qual` | misi kualifikasi | deteksi, depth, trigger | `/rov/control/command` |

### Message

| Message | Isi |
|---|---|
| `ROVControl` | `surge sway heave roll pitch yaw grip` (-1…+1), `arm`, `alt_hold`, field mentah `*_present` / `*_button` |
| `ROVAttitude` | `roll pitch yaw` dalam derajat |
| `ROVDepth` | `depth` (m), `pressure` (Pa) |
| `ROVCamera` | metadata frame + `ROVDetection[]` |
| `ROVDetection` | `class_id`, bbox, `error_x`, `error_x_norm`, `score` |

Operator hanya mengirim `*_button`; `failsafe_node` yang mengubahnya menjadi
toggle, sehingga tombol tertahan tidak membuat state berganti terus.

### Kanal RC

| Kanal | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| Field | roll | pitch | heave | yaw | surge | sway | grip |

PWM gerak 1160–1840 (netral 1500), gripper 1000–2000. Kanal 8–18 diisi `65535`.

## Failsafe

| Lapis | Lokasi | Kondisi | Aksi |
|---|---|---|---|
| Input | `failsafe_node` | tanpa input 0,5 s | netral + reset toggle |
| Command | `control_node` | tanpa command 0,5 s | netral + disarm + MANUAL |
| Link | `control_node` | tanpa heartbeat 3 s | `LINK=LOST` + disarm |
| Shutdown | `control_node` | Ctrl+C | netral + disarm |

Prioritas input: **joystick → keyboard → failsafe**.

## Konfigurasi

| Yang diubah | Lokasi |
|---|---|
| Fase, durasi, dan tenaga misi AUV | tabel `PHASES` di `rovros/rovros/rov_videosubmission.py` |
| Kedalaman, waktu, gain SAUVC | `rovros/config/sauvc.yaml` |
| PWM, timeout, port UDP | konstanta di source node masing-masing |

Dengan `--symlink-install`, perubahan file Python cukup restart node. File
YAML dibaca saat node start, jadi restart juga diperlukan.

## Troubleshooting

| Gejala | Solusi |
|---|---|
| Pixhawk tidak terdeteksi | cek `ls /dev/ttyACM*`, sesuaikan `DEVICE` |
| `Waiting for Pixhawk heartbeat` | router belum jalan |
| `FAILSAFE=ACTIVE` terus | belum ada paket input UDP |
| `LINK=LOST` | kabel serial terputus |
| `Mode ALT_HOLD not available` | frame type Pixhawk harus mendukung `ALT_HOLD` |
| `ros2 launch` gagal | `source install/setup.bash` di terminal itu |

## Known Issues

1. `camera_node` hanya menampilkan jendela: belum merekam file dan belum
   publish `/sauvc/camera/image`, sehingga misi kualifikasi di robot asli belum
   punya sumber gambar.
2. `RUNBOOK_SIMULASI.md` yang dirujuk `sauvc_qual_sim.launch.py` belum ada.
3. `rov_startup.launch.py` masih template lama dan tidak menjalankan
   `failsafe_node`.
4. IP dan port masih hardcoded di script pengirim UDP.
5. Belum ada unit test nyata untuk ketiga package.

## Lisensi

Apache-2.0 — lihat [`LICENSE`](LICENSE).
