# ADB ROV — ROS 2 Workspace

Workspace [ROS 2 Humble](https://docs.ros.org/en/humble/) untuk **ROV (Remotely Operated Vehicle)** tim **Project ROV ADB DIKE**.

Workspace ini menjembatani **PC operator** dan **Pixhawk** di dalam ROV: menerima
perintah joystick/keyboard lewat UDP (JSON), mengubahnya menjadi **RC override
MAVLink**, membaca **attitude** dan **kedalaman**, serta menahan ROV tetap aman
lewat **failsafe berlapis**. Semua node berjalan di **Jetson**; PC operator hanya
mengirim paket UDP.

---

## Arsitektur singkat

```
PC operator ── JSON/UDP :5005 (joystick), :5006 (keyboard) ──► Jetson
Jetson      ── joyudp/keyboard → failsafe → control ──► MAVLink ──► Pixhawk
            ── att/depth/rolltrig/videosubmission ──► topik /rov/*
mavlink-routerd: /dev/ttyACM0 (57600) → TCP 14550–14553
```

Pixhawk hanya punya satu port serial, sedangkan empat pihak perlu bicara
dengannya. `mavlink-routerd` membuka serial sekali lalu memecahnya:

| Port | Dipakai | Fungsi |
|---|---|---|
| `14550` | QGroundControl | monitoring & kalibrasi |
| `14551` | `control_node` | RC override, ARM, ganti mode |
| `14552` | `depth_node` | `SCALED_PRESSURE2` |
| `14553` | `att_node` | `ATTITUDE` |

## Struktur repository

```
src/
├── rov_msgs/                     # Package message kustom (ament_cmake)
│   ├── CMakeLists.txt
│   ├── package.xml
│   └── msg/
│       ├── ROVAttitude.msg       # roll, pitch, yaw (derajat)
│       ├── ROVControl.msg        # perintah gerak + tombol + status
│       └── ROVDepth.msg          # depth (m), pressure (Pa)
│
├── rovros/                       # Semua node Python (ament_python)
│   ├── package.xml
│   ├── setup.py                  # daftar entry point executable
│   └── rovros/
│       ├── rov_joyudp.py          # joyudp_node          — penerima joystick UDP
│       ├── rov_keyboardudp.py     # keyboard_node        — penerima keyboard UDP
│       ├── rov_failsafe.py        # failsafe_node        — penggabung input + watchdog
│       ├── rov_control.py         # control_node         — MAVLink → Pixhawk
│       ├── rov_att.py             # att_node             — attitude dari Pixhawk
│       ├── rov_depth.py           # depth_node           — kedalaman dari Pixhawk
│       ├── rov_camera.py          # camera_node          — preview kamera OpenCV
│       ├── rov_rolltrig.py        # rolltrig_node        — deteksi kemiringan → trigger misi
│       └── rov_videosubmission.py # videosubmission_node — urutan fase misi AUV
│
├── rov_startup/                  # Launch files (ament_python)
│   ├── package.xml
│   ├── setup.py
│   └── launch/
│       ├── rov_joystick.launch.py        # mode joystick (lengkap)
│       ├── rov_keyboard.launch.py        # mode keyboard (lengkap)
│       ├── rov_startup.launch.py         # template lama (lihat Known Issues)
│       └── rov_videosubmission.launch.py # mode misi AUV tanpa operator
│
└── scripts/
    ├── script_mavrouter.sh              # Menjalankan mavlink-routerd + cek prasyarat
    ├── rov_joy_sendudp_windows.py       # pengirim UDP joystick dari PC operator (pygame)
    └── rov_keyboard_sendudp_windows.py  # pengirim UDP keyboard dari PC operator (pygame)
```

## Prasyarat

- **Jetson** Ubuntu 22.04, Pixhawk via USB (`/dev/ttyACM0` @ 57600), kamera USB (`/dev/video0`)
- **PC operator**: joystick + keyboard, satu jaringan dengan Jetson
- ROS 2 Humble, `mavlink-router`, Python 3.10

```bash
# Jetson / onboard
sudo apt install -y python3-pymavlink python3-opencv python3-numpy mavlink-router
sudo usermod -aG dialout $USER   # sekali saja, lalu logout

# PC operator (Windows), untuk script pengirim UDP
pip install pygame
```

## Instalasi

```bash
mkdir -p ~/rovros2_ws/src
cd ~/rovros2_ws/src
git clone https://github.com/Project-ROV-ADB-DIKE/src.git .

cd ~/rovros2_ws
source /opt/ros/humble/setup.bash
sudo rosdep init && rosdep update          # sekali saja
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash                  # ulangi di setiap terminal baru
```

Verifikasi:

```bash
ros2 pkg list | grep rov                   # rov_msgs, rovros, rov_startup
ros2 interface show rov_msgs/msg/ROVControl
```

## Menjalankan

Urutannya penting: **router dulu, baru node ROS**.

### 1. MAVLink router (terminal 1)

```bash
cd ~/rovros2_ws/src
./scripts/script_mavrouter.sh
```

Script mengecek instalasi router, keberadaan `/dev/ttyACM0`, permission device,
lalu menjalankan router dengan 4 endpoint. Jika muncul "mavlink-routerd sudah
berjalan":

```bash
sudo systemctl stop mavlink-router.service   # atau: sudo pkill mavlink-routerd
```

### 2. Node ROS (terminal 2, sudah di-source)

| Mode | Perintah |
|---|---|
| Joystick | `ros2 launch rov_startup rov_joystick.launch.py` |
| Keyboard | `ros2 launch rov_startup rov_keyboard.launch.py` |
| AUV / video submission | `ros2 launch rov_startup rov_videosubmission.launch.py` |

- **Joystick/keyboard** menjalankan penerima input, `failsafe_node`,
  `control_node`, `att_node`, `depth_node`, dan `camera_node`.
- **Video submission** menjalankan `control_node`, `att_node`, `depth_node`,
  `rolltrig_node`, dan `videosubmission_node`. `failsafe_node` **tidak**
  dijalankan karena menulis ke topik yang sama dengan node misi.

> **Jetson headless:** `camera_node` akan gagal membuka jendela OpenCV. Comment
> node tersebut di launch file, atau jalankan node lain secara manual.

`control_node` mencetak status tiap detik:

```
[ROV] MODE=MANUAL | ARM=DISARMED | FAILSAFE=ACTIVE | LINK=ok
```

`FAILSAFE=ACTIVE` normal selama belum ada input pertama.

### 3. Input dari PC operator

Payload JSON sama untuk joystick dan keyboard; pembedanya hanya flag
`*_present`:

```json
{"surge":0.5,"sway":0,"heave":0,"yaw":0,
 "arm_button":false,"alt_hold_button":false,"grip_button":false,
 "joystick_present":true}
```

Script siap pakai di PC operator (sesuaikan `UDP_IP` dengan IP Jetson):

```bash
python scripts/rov_joy_sendudp_windows.py       # joystick → UDP :5005
python scripts/rov_keyboard_sendudp_windows.py  # keyboard → UDP :5006
```

> Kirim terus-menerus (20–50 Hz). `failsafe_node` menganggap input hilang setelah
> **0,5 detik**, lalu ROV langsung netral + disarm.

### 4. Mode video submission (AUV)

Misi berjalan tanpa joystick, keyboard, maupun WiFi. Trigger: miringkan ROV ke
kanan **> 50°** selama **0,4 detik**. Misi berjalan mengikuti tabel `PHASES` (ARM → DIVE → FORWARD → TURN → BACK →
STOP) dengan `ALT_HOLD`; trigger lagi saat misi berjalan berarti **abort**
(netral + disarm + MANUAL).

```bash
# uji tanpa air (thruster dimatikan): picu misi manual
ros2 topic pub --once /rov/mission/trigger std_msgs/msg/Empty "{}"

# pantau perintah yang dikirim ke Pixhawk
ros2 topic echo /rov/control/command
```

Detail desain, tabel fase, dan hasil uji ada di
[`PROGRES_03112026.md`](PROGRES_03112026.md).

## Node dan topik

| Node (executable) | Subscribe | Publish |
|---|---|---|
| `joyudp_node` | UDP `:5005` | `/rov/input/joystick` |
| `keyboard_node` | UDP `:5006` | `/rov/input/keyboard` |
| `failsafe_node` | `/rov/input/joystick`, `/rov/input/keyboard` | `/rov/control/command` |
| `control_node` | `/rov/control/command` | MAVLink `:14551` |
| `att_node` | MAVLink `:14553` | `/rov/sensor/attitude` (10 Hz) |
| `depth_node` | MAVLink `:14552` | `/rov/sensor/depth` (10 Hz) |
| `rolltrig_node` | `/rov/sensor/attitude` | `/rov/mission/trigger` |
| `videosubmission_node` | `/rov/mission/trigger` | `/rov/control/command` (20 Hz) |
| `camera_node` | kamera V4L2 | jendela OpenCV |

### Message

- **`ROVControl`** — `surge sway heave roll pitch yaw grip` (`float32`, -1.0…+1.0),
  `arm alt_hold` (`bool`), plus field mentah `*_present` dan `*_button`.
  Operator hanya mengirim `*_button`; `failsafe_node` yang mengubahnya menjadi
  toggle, sehingga tombol tertahan tidak membuat state berganti terus.
- **`ROVAttitude`** — `roll pitch yaw` dalam derajat (dikonversi dari radian).
- **`ROVDepth`** — `depth` (m) dan `pressure` (Pa). Nol depth = posisi saat
  `depth_node` pertama start, jadi nyalakan ROV di permukaan air.

### Pemetaan kanal RC (`control_node`)

| Kanal | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| Field | `roll` | `pitch` | `heave` | `yaw` | `surge` | `sway` | `grip` |
| PWM | 1160–1840 | 1160–1840 | 1160–1840 | 1160–1840 | 1160–1840 | 1160–1840 | 1000–2000 |

Netral `1500`. Kanal 8–18 diisi `65535` (diabaikan). Rentang gerak sengaja
dibatasi ±85% agar tidak menabrak batas ESC/servo; gripper memakai rentang penuh.

## Failsafe

| # | Lapis | Lokasi | Trigger | Aksi |
|---|---|---|---|---|
| 1 | Input watchdog | `failsafe_node` | tidak ada input 0,5 s | netral + reset toggle |
| 2 | Command watchdog | `control_node` | tidak ada command 0,5 s | PWM netral + disarm + MANUAL |
| 3 | Link watchdog | `control_node` | tidak ada heartbeat 3 s | `LINK=LOST` + disarm |
| 4 | Safe shutdown | `control_node` | Ctrl+C | netral + disarm |

Prioritas input: **joystick → keyboard → failsafe**. Saat failsafe, `arm`,
`alt_hold`, dan `grip` di-reset agar tidak ada state yang tertinggal.

## Konfigurasi

Nilai berikut di-hardcode sebagai konstanta di source. Ubah lalu rebuild; dengan
`--symlink-install`, perubahan file Python cukup restart node.

| File | Konstanta penting |
|---|---|
| `rov_control.py` | `PWM_MIN/MAX` 1160/1840, `COMMAND_TIMEOUT` 0,5 s, `HEARTBEAT_TIMEOUT` 3 s |
| `rov_failsafe.py` | `TIMEOUT` 0,5 s |
| `rov_joyudp.py` / `rov_keyboardudp.py` | `UDP_PORT` 5005 / 5006 |
| `rov_camera.py` | `CAMERA_INDEX` 0, 1920×1080 @ 30 FPS |
| `rov_depth.py` | `WATER_DENSITY` 1025 kg/m³, `GRAVITY` 9,81 m/s² |
| `rov_rolltrig.py` | `TRIGGER_ANGLE` 50°, `MIN_HOLD_TIME` 0,4 s |
| `rov_videosubmission.py` | tabel `PHASES` (durasi & tenaga per fase) |
| `script_mavrouter.sh` | `DEVICE` `/dev/ttyACM0`, `BAUD` 57600, port 14550–14553 |

> Jika port endpoint diubah di script router, sesuaikan juga string koneksi di
> `rov_control.py`, `rov_depth.py`, dan `rov_att.py`.

## Troubleshooting

| Gejala | Solusi |
|---|---|
| `mavlink-routerd belum terinstall` | `sudo apt install mavlink-router` |
| Pixhawk `/dev/ttyACM0` tidak terdeteksi | cek `ls /dev/ttyACM*`, sesuaikan `DEVICE` |
| `mavlink-routerd sudah berjalan` | `sudo systemctl stop mavlink-router.service` |
| `Waiting for Pixhawk heartbeat...` | router belum jalan atau port `14551` salah |
| `FAILSAFE=ACTIVE` terus-menerus | belum ada paket input; kirim JSON ≥ 20 Hz |
| `Invalid JSON received` | payload bukan JSON valid satu baris |
| `LINK=LOST` | kabel serial terputus; restart router + `control_node` |
| `Cannot open camera` | cek `ls /dev/video*`, sesuaikan `CAMERA_INDEX` |
| `Mode ALT_HOLD not available` | frame type Pixhawk harus mendukung `ALT_HOLD` |
| `ros2 launch` gagal, package tidak ditemukan | `source install/setup.bash` di terminal itu |

Diagnostik cepat:

```bash
ros2 node list
ros2 topic hz /rov/control/command
cat log/latest_build/rovros/stdout_stderr.log
```

## Known Issues

1. `rov_startup.launch.py` adalah template lama dan tidak menjalankan
   `failsafe_node`. Gunakan `rov_joystick`, `rov_keyboard`, atau
   `rov_videosubmission`.
2. Test linter masih template; belum ada unit test nyata untuk ketiga package.
3. `camera_node` hanya menampilkan jendela: belum merekam ke file dan belum
   streaming ke PC operator, sehingga syarat rekaman video submission belum
   terpenuhi.
4. IP dan port masih hardcoded (`192.168.2.2`, `5005`, `5006`); belum lewat
   parameter/launch argument.
5. `scripts/` berada di luar package colcon, jadi tidak ikut ter-install dan
   harus dijalankan dari path repo.

## Lisensi

Apache-2.0 — lihat [`LICENSE`](LICENSE).

## Repository

<https://github.com/Project-ROV-ADB-DIKE/src>
