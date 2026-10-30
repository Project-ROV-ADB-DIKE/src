# ADB ROV — ROS 2 Workspace

Workspace [ROS 2 Humble](https://docs.ros.org/en/humble/) untuk **ROV (Remotely Operated Vehicle)** tim **Project ROV ADB DIKE**.

Workspace ini menjadi jembatan antara **PC operator** dan **Pixhawk** di dalam ROV:

- menerima perintah gerak dari **joystick** atau **keyboard** lewat UDP (JSON),
- menerjemahkannya menjadi **RC override MAVLink** ke Pixhawk,
- membaca balik **attitude** dan **kedalaman** dari Pixhawk,
- dan menjaga ROV tetap aman lewat **failsafe berlapis** saat koneksi atau input terputus.

Semua node berjalan di **Jetson** (onboard). PC operator hanya mengirim paket UDP dan menerima video.

---

## Daftar Isi

1. [Fitur Utama](#1-fitur-utama)
2. [Arsitektur Sistem](#2-arsitektur-sistem)
3. [Struktur Repository](#3-struktur-repository)
4. [Prasyarat](#4-prasyarat)
5. [Instalasi](#5-instalasi)
6. [Cara Menjalankan](#6-cara-menjalankan)
7. [Referensi Topik dan Message](#7-referensi-topik-dan-message)
8. [Mekanisme Keselamatan (Failsafe)](#8-mekanisme-keselamatan-failsafe)
9. [Konfigurasi](#9-konfigurasi)
10. [Troubleshooting](#10-troubleshooting)
11. [Known Issues](#11-known-issues)

---

## 1. Fitur Utama

| Fitur | Keterangan |
|---|---|
| **Kontrol 6-DOF** | `surge`, `sway`, `heave`, `roll`, `pitch`, `yaw` — masing-masing bernilai `-1.0` s/d `+1.0` |
| **Gripper** | Satu kanal PWM terpisah, `-1.0` = buka, `+1.0` = tutup |
| **Dua sumber input** | Joystick (UDP `5005`) dan keyboard (UDP `5006`). **Joystick selalu diprioritaskan** |
| **Mode ARM & ALT_HOLD** | Toggle edge-triggered, aman dari tombol yang tertahan |
| **Failsafe berlapis** | 4 lapis: watchdog input, watchdog command, watchdog heartbeat Pixhawk, dan safe shutdown (lihat [§8](#8-mekanisme-keselamatan-failsafe)) |
| **Telemetri** | Attitude (derajat) dan kedalaman air (meter) pada 10 Hz |
| **Kamera live** | 1080p @ 30 FPS via OpenCV (`MJPG` agar bandwidth USB rendah) |

---

## 2. Arsitektur Sistem

```
┌─────────────────────┐
│   PC OPERATOR       │
│                     │
│  joystick ──────────┼──── JSON/UDP :5005 ────┐
│  keyboard ──────────┼──── JSON/UDP :5006 ────┤
│                     │                        │
│  QGroundControl ────┼──── UDP :14550 ────────┤
└─────────────────────┘                        │
                                               ▼
                        ┌──────────────────────────────────────────┐
                        │            JETSON (onboard)              │
                        │                                          │
   :5005 ───────────────►  joyudp_node    ──► /rov/input/joystick   │
   :5006 ───────────────►  keyboard_node ──► /rov/input/keyboard    │
                        │                          │               │
                        │                          ▼               │
                        │                    failsafe_node         │
                        │          (prioritas joystick, toggle,     │
                        │           watchdog 0.5 s)                 │
                        │                          │               │
                        │                          ▼               │
                        │              /rov/control/command         │
                        │                          │               │
                        │                          ▼               │
                        │                    control_node ──────────┼──► :14551
                        │                                          │
                        │   att_node   ◄───────────────────────────┼──◄ :14553
                        │     └──► /rov/sensor/attitude            │
                        │   depth_node ◄───────────────────────────┼──◄ :14552
                        │     └──► /rov/sensor/depth               │
                        │   camera_node ──► jendela OpenCV         │
                        └──────────────────────────────────────────┘
                                               ▲
                                               │
                        ┌──────────────────────┴───────────────────┐
                        │           mavlink-routerd                │
                        │   (hub: 1 serial → 4 endpoint TCP)       │
                        └──────────────────────┬───────────────────┘
                                               │ serial /dev/ttyACM0 @ 57600
                                               ▼
                        ┌──────────────────────────────────────────┐
                        │               PIXHAWK                    │
                        │   (flight controller, mode MANUAL /      │
                        │    ALT_HOLD, output ke thruster & servo) │
                        └──────────────────────────────────────────┘
```

### Kenapa pakai `mavlink-routerd`?

Pixhawk hanya punya **satu** port serial, sementara ada **empat** pihak yang perlu bicara dengannya secara bersamaan (QGC, kontrol, kedalaman, attitude). `mavlink-routerd` membuka serial sekali lalu memecahnya menjadi beberapa endpoint TCP lokal, sehingga tiap node ROS cukup konek ke `127.0.0.1:<port>` — tidak perlu berebut `/dev/ttyACM0`.

| Port | Dipakai oleh | Fungsi |
|---|---|---|
| `14550` | QGroundControl (PC operator) | Monitoring & kalibrasi manual |
| `14551` | `control_node` | Kirim RC override, ARM/DISARM, ganti mode |
| `14552` | `depth_node` | Baca `SCALED_PRESSURE2` |
| `14553` | `att_node` | Baca `ATTITUDE` |

---

## 3. Struktur Repository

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
│       ├── rov_joyudp.py         # joyudp_node     — penerima joystick UDP
│       ├── rov_keyboardudp.py    # keyboard_node   — penerima keyboard UDP
│       ├── rov_failsafe.py       # failsafe_node   — penggabung input + watchdog
│       ├── rov_control.py        # control_node    — MAVLink → Pixhawk
│       ├── rov_att.py            # att_node        — attitude dari Pixhawk
│       ├── rov_depth.py          # depth_node      — kedalaman dari Pixhawk
│       └── rov_camera.py         # camera_node     — preview kamera OpenCV
│
├── rov_startup/                  # Launch files (ament_python)
│   ├── package.xml
│   ├── setup.py
│   └── launch/
│       ├── rov_joystick.launch.py  # mode joystick (lengkap)
│       ├── rov_keyboard.launch.py  # mode keyboard (lengkap)
│       └── rov_startup.launch.py   # template lama (lihat Known Issues)
│
└── scripts/
    └── script_mavrouter.sh       # Menjalankan mavlink-routerd + cek prasyarat
```

### Daftar Node

| Executable | Nama node | Subscribe | Publish |
|---|---|---|---|
| `joyudp_node` | `joystick_udp_node` | UDP `:5005` | `/rov/input/joystick` |
| `keyboard_node` | `keyboard_udp_node` | UDP `:5006` | `/rov/input/keyboard` |
| `failsafe_node` | `rov_failsafe_node` | `/rov/input/joystick`, `/rov/input/keyboard` | `/rov/control/command` |
| `control_node` | `rov_control_node` | `/rov/control/command` | MAVLink `:14551` |
| `att_node` | `rov_attitude_node` | MAVLink `:14553` | `/rov/sensor/attitude` |
| `depth_node` | `rov_depth_node` | MAVLink `:14552` | `/rov/sensor/depth` |
| `camera_node` | `rov_camera_node` | Kamera V4L2 | Jendela OpenCV |

---

## 4. Prasyarat

### Perangkat

- **Jetson** (onboard ROV) dengan **Ubuntu 22.04**
- **Pixhawk** terhubung via USB, terdeteksi sebagai `/dev/ttyACM0` @ `57600` baud
- **Kamera USB** terdeteksi sebagai `/dev/video0`
- **PC operator**: joystick + keyboard, berada di jaringan yang sama dengan Jetson

### Software

| Software | Versi / Catatan |
|---|---|
| ROS 2 | **Humble Hawksbill** |
| Python | 3.10 (bawaan Ubuntu 22.04) |
| `pymavlink` | Library MAVLink untuk Python |
| `opencv-python` | Untuk `camera_node` |
| `numpy` | Untuk konversi radian → derajat di `att_node` |
| `mavlink-routerd` | Dari package `mavlink-router` |

### Instalasi dependency sistem

```bash
# ROS 2 Humble (lewati jika sudah terpasang)
# https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html

# Library Python
sudo apt install -y python3-pymavlink python3-opencv python3-numpy

# MAVLink Router
sudo apt install -y mavlink-router
```

### Izin akses serial (sekali saja)

Agar tidak perlu `sudo` setiap kali mengakses Pixhawk:

```bash
sudo usermod -aG dialout $USER
# logout lalu login kembali agar group berlaku
```

Script `script_mavrouter.sh` juga sudah melakukan `sudo chmod 666 /dev/ttyACM0` sebagai cadangan.

---

## 5. Instalasi

```bash
# 1. Siapkan workspace
mkdir -p ~/ros2_projects/rovros2_ws/src
cd ~/ros2_projects/rovros2_ws/src

# 2. Clone repository ini
git clone https://github.com/Project-ROV-ADB-DIKE/src.git .

# 3. Install dependency ROS
cd ~/ros2_projects/rovros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y

# 4. Build
colcon build --symlink-install

# 5. Source workspace (lakukan di setiap terminal baru)
source install/setup.bash
```

> **Tips:** tambahkan baris berikut ke `~/.bashrc` agar tidak perlu source manual:
>
> ```bash
> source /opt/ros/humble/setup.bash
> source ~/ros2_projects/rovros2_ws/install/setup.bash
> ```

### Verifikasi build

```bash
ros2 pkg list | grep rov
# harus muncul: rov_msgs, rovros, rov_startup

ros2 interface show rov_msgs/msg/ROVControl
```

---

## 6. Cara Menjalankan

Urutan ini penting: **router dulu, baru node ROS**.

### Langkah 1 — Jalankan MAVLink Router

Di terminal pertama, pada Jetson:

```bash
cd ~/ros2_projects/rovros2_ws/src
./scripts/script_mavrouter.sh
```

Script ini akan:

1. memastikan `mavlink-routerd` terinstall,
2. memastikan Pixhawk ada di `/dev/ttyACM0`,
3. memastikan tidak ada instance `mavlink-routerd` lain yang berjalan,
4. menset permission device,
5. menjalankan router dengan 4 endpoint (`14550`–`14553`).

Output yang diharapkan:

```
ADB ROV - MAVLink Router

Connecting to Pixhawk pada /dev/ttyACM0...
```

Biarkan terminal ini terbuka. Tekan `Ctrl+C` untuk menghentikan router.

> **Jika muncul `mavlink-routerd sudah berjalan`**, hentikan dulu service-nya:
>
> ```bash
> sudo systemctl stop mavlink-router.service
> # atau
> sudo pkill mavlink-routerd
> ```

### Langkah 2 — Jalankan node ROS

Di terminal kedua (jangan lupa `source`), pilih **salah satu** mode:

**Mode joystick:**

```bash
ros2 launch rov_startup rov_joystick.launch.py
```

**Mode keyboard:**

```bash
ros2 launch rov_startup rov_keyboard.launch.py
```

Kedua launch file menjalankan node yang sama, hanya berbeda node penerima input
(`joyudp_node` vs `keyboard_node`):

| Node | Fungsi |
|---|---|
| `joyudp_node` / `keyboard_node` | Penerima input UDP |
| `failsafe_node` | Penggabung input + watchdog |
| `control_node` | Pengirim perintah ke Pixhawk |
| `att_node` | Telemetri attitude |
| `depth_node` | Telemetri kedalaman |
| `camera_node` | Preview kamera |

> **Jetson headless (tanpa monitor):** `camera_node` akan gagal membuka jendela
> OpenCV. Comment/blokir bagian `Node(... executable='camera_node' ...)` di file
> launch, atau jalankan manual tanpa kamera:
>
> ```bash
> ros2 run rovros joyudp_node    &
> ros2 run rovros failsafe_node  &
> ros2 run rovros control_node   &
> ros2 run rovros att_node       &
> ros2 run rovros depth_node     &
> ```

Setelah semua node hidup, `control_node` akan mencetak status tiap 1 detik:

```
[ROV] MODE=MANUAL | ARM=DISARMED | FAILSAFE=ACTIVE | LINK=ok
```

`FAILSAFE=ACTIVE` di sini **normal** selama belum ada input — ROV sengaja
ditahan disarm sampai perintah pertama masuk.

### Langkah 3 — Kirim input dari PC operator

PC operator mengirim **JSON via UDP** ke IP Jetson. Format payload untuk
joystick dan keyboard **sama**; yang membedakan hanya flag `joystick_present`
dan `keyboard_present`.

**Contoh payload joystick** (kirim ke `:5005`):

```json
{
  "surge": 0.5,
  "sway": 0.0,
  "heave": 0.0,
  "yaw": 0.0,
  "arm_button": false,
  "alt_hold_button": false,
  "grip_button": false,
  "joystick_present": true
}
```

**Contoh payload keyboard** (kirim ke `:5006`):

```json
{
  "surge": 0.0,
  "sway": 0.0,
  "heave": 0.3,
  "yaw": 0.0,
  "arm_button": false,
  "alt_hold_button": false,
  "grip_button": false,
  "keyboard_present": true
}
```

**Tes cepat dari PC operator** (ganti `JETSON_IP` dengan IP Jetson):

```bash
# Tes koneksi: maju pelan selama 1 detik
echo '{"surge":0.3,"sway":0,"heave":0,"yaw":0,"joystick_present":true}' \
  | socat - UDP-DATAGRAM:JETSON_IP:5005

# Atau pakai Python
python3 -c "
import socket, json
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.sendto(json.dumps({'surge':0.3,'sway':0,'heave':0,'yaw':0,
                     'joystick_present':True}).encode(), ('JETSON_IP', 5005))
"
```

> ⚠️ Paket input **harus dikirim terus-menerus** (idealnya 20–50 Hz). Node
> `failsafe_node` menganggap input hilang jika tidak ada paket selama **0.5 detik**,
> dan ROV akan langsung masuk failsafe (netral + disarm).

### Verifikasi

```bash
# Daftar topik yang aktif
ros2 topic list

# Lihat data attitude
ros2 topic echo /rov/sensor/attitude

# Lihat kedalaman
ros2 topic echo /rov/sensor/depth

# Lihat perintah final yang dikirim ke Pixhawk
ros2 topic echo /rov/control/command

# Cek rate publish
ros2 topic hz /rov/sensor/attitude   # ~10 Hz
```

---

## 7. Referensi Topik dan Message

### Topik

| Topik | Tipe | Publisher | Subscriber | Rate |
|---|---|---|---|---|
| `/rov/input/joystick` | `rov_msgs/ROVControl` | `joyudp_node` | `failsafe_node` | ikut paket UDP |
| `/rov/input/keyboard` | `rov_msgs/ROVControl` | `keyboard_node` | `failsafe_node` | ikut paket UDP |
| `/rov/control/command` | `rov_msgs/ROVControl` | `failsafe_node` | `control_node` | 50 Hz |
| `/rov/sensor/attitude` | `rov_msgs/ROVAttitude` | `att_node` | *(bebas)* | 10 Hz |
| `/rov/sensor/depth` | `rov_msgs/ROVDepth` | `depth_node` | *(bebas)* | 10 Hz |

### `rov_msgs/msg/ROVControl`

```text
# linear movement
float32 surge
float32 sway
float32 heave

# angular movement
float32 roll
float32 pitch
float32 yaw

# gripper: -1.0 open (PWM 1000), +1.0 close (PWM 2000)
float32 grip

# command
bool arm
bool alt_hold

# raw hardware input (sender -> receiver -> failsafe_node)
bool joystick_present
bool keyboard_present
bool arm_button
bool alt_hold_button
bool grip_button
```

| Field | Rentang | Satuan | Catatan |
|---|---|---|---|
| `surge` | `-1.0` … `+1.0` | — | Maju/mundur. `0.0` = netral |
| `sway` | `-1.0` … `+1.0` | — | Geser kiri/kanan |
| `heave` | `-1.0` … `+1.0` | — | Naik/turun (throttle vertikal) |
| `roll` | `-1.0` … `+1.0` | — | Rotasi sumbu depan-belakang |
| `pitch` | `-1.0` … `+1.0` | — | Rotasi sumbu kiri-kanan |
| `yaw` | `-1.0` … `+1.0` | — | Belok kiri/kanan |
| `grip` | `-1.0` … `+1.0` | — | `-1.0` buka, `+1.0` tutup |
| `arm` | `true`/`false` | — | **Hasil toggle** di `failsafe_node` |
| `alt_hold` | `true`/`false` | — | **Hasil toggle** di `failsafe_node` |
| `arm_button` | `true`/`false` | — | Tombol mentah, untuk edge-detection |
| `alt_hold_button` | `true`/`false` | — | Tombol mentah |
| `grip_button` | `true`/`false` | — | Tombol mentah |
| `joystick_present` | `true`/`false` | — | Status hardware |
| `keyboard_present` | `true`/`false` | — | Status hardware |

> **Penting:** `arm`, `alt_hold`, dan `grip` **tidak** dikirim langsung oleh PC
> operator. Operator hanya mengirim tombol mentah (`*_button`), lalu
> `failsafe_node` yang mengubahnya menjadi state toggle. Ini mencegah tombol yang
> tertahan menyebabkan ROV terus-terusan berganti state.

### `rov_msgs/msg/ROVAttitude`

```text
# Degrees
float32 roll
float32 pitch
float32 yaw
```

Diambil dari pesan MAVLink `ATTITUDE` (aslinya radian), lalu dikonversi ke
**derajat** oleh `att_node`.

### `rov_msgs/msg/ROVDepth`

```text
float32 depth
float32 pressure
```

| Field | Satuan | Catatan |
|---|---|---|
| `pressure` | Pascal (Pa) | Tekanan absolut dari `SCALED_PRESSURE2` |
| `depth` | meter (m) | Relatif terhadap tekanan saat node **pertama kali start** |

> `depth` dihitung dengan rumus `(P - P_surface) / (ρ × g)`, dengan
> `ρ = 1025 kg/m³` (air laut) dan `g = 9.81 m/s²`. Artinya **nol meter = posisi ROV
> saat Jetson dinyalakan**, bukan harus tepat di permukaan. Nyalakan ROV di
> permukaan air agar pembacaan akurat.

### Pemetaan kanal RC

`control_node` mengirim RC override ke kanal 1–7 dengan urutan tetap:

| Kanal | Field `ROVControl` | PWM netral | PWM min/max |
|---|---|---|---|
| 1 | `roll` | 1500 | 1160 / 1840 |
| 2 | `pitch` | 1500 | 1160 / 1840 |
| 3 | `heave` | 1500 | 1160 / 1840 |
| 4 | `yaw` | 1500 | 1160 / 1840 |
| 5 | `surge` | 1500 | 1160 / 1840 |
| 6 | `sway` | 1500 | 1160 / 1840 |
| 7 | `grip` | 1500 | 1000 / 2000 |

Kanal 8–18 diisi `65535` (= "abaikan kanal ini").

> **Kenapa hanya 1160–1840 (±85%)?** Pembatasan ini disengaja agar tidak
> menabrak batas fisik ESC/servo. Gripper dikecualikan karena butuh rentang penuh
> 1000–2000.

---

## 8. Mekanisme Keselamatan (Failsafe)

Ada **empat** lapis pengamanan yang bekerja independen:

| # | Lapis | Lokasi | Kondisi trigger | Aksi |
|---|---|---|---|---|
| 1 | **Input watchdog** | `failsafe_node` | Tidak ada input joystick/keyboard selama **0.5 s** | Publish `ROVControl()` netral + reset toggle `arm`, `alt_hold`, `grip` |
| 2 | **Command watchdog** | `control_node` | Tidak ada `/rov/control/command` selama **0.5 s** | PWM netral + DISARM + mode MANUAL |
| 3 | **Link watchdog** | `control_node` | Tidak ada heartbeat Pixhawk selama **3 s** | Log `LINK=LOST` + DISARM |
| 4 | **Safe shutdown** | `control_node` | Node dimatikan (`Ctrl+C`) | PWM netral + DISARM sebelum exit |

### Prioritas input

```
joystick aktif?  ──ya──► pakai joystick
      │
      tidak
      ▼
keyboard aktif?  ──ya──► pakai keyboard
      │
      tidak
      ▼
   FAILSAFE ──► netral + reset semua toggle
```

### Perubahan state yang dilaporkan

`failsafe_node` mencetak perpindahan sumber input, dan `control_node` mencetak
perubahan mode/arm:

```
[WARN] [rov_failsafe]: SOURCE: FAILSAFE -> JOYSTICK
[INFO] [rov_failsafe]: ARM = True
[INFO] [rov_failsafe]: ALT_HOLD = True
[INFO] [rov_failsafe]: GRIP = 1.0
[WARN] [rov_control]: ARM command sent
[INFO] [rov_control]: Set mode: ALT_HOLD
```

### Status periodik `control_node`

```
[ROV] MODE=ALT_HOLD | ARM=ARMED | FAILSAFE=off | LINK=ok
       │              │            │              │
       │              │            │              └─ heartbeat Pixhawk
       │              │            └─ command watchdog
       │              └─ status ARM dari heartbeat Pixhawk
       └─ mode Pixhawk saat ini
```

---

## 9. Konfigurasi

Semua nilai berikut di-hardcode sebagai konstanta di source. Ubah lalu **rebuild**
(`colcon build --symlink-install` umumnya tidak perlu rebuild untuk file Python,
cukup restart node).

### `rovros/rovros/rov_control.py`

| Konstanta | Default | Efek |
|---|---|---|
| `PWM_MIN` | `1160` | PWM minimum untuk gerak (±85%) |
| `PWM_MAX` | `1840` | PWM maksimum untuk gerak (±85%) |
| `COMMAND_TIMEOUT` | `0.5` s | Batas waktu tanpa command sebelum failsafe |
| `HEARTBEAT_TIMEOUT` | `3.0` s | Batas waktu tanpa heartbeat Pixhawk |
| `failsafe_interval` | `0.2` s | Jarak antar DISARM/MANUAL saat failsafe |

### `rovros/rovros/rov_failsafe.py`

| Konstanta | Default | Efek |
|---|---|---|
| `TIMEOUT` | `0.5` s | Batas waktu tanpa input sebelum dianggap FAILSAFE |

### `rovros/rovros/rov_joyudp.py`

| Konstanta | Default | Efek |
|---|---|---|
| `UDP_PORT` | `5005` | Port UDP untuk joystick |
| `TOPIC` | `/rov/input/joystick` | Topik tujuan |

### `rovros/rovros/rov_keyboardudp.py`

| Konstanta | Default | Efek |
|---|---|---|
| `UDP_PORT` | `5006` | Port UDP untuk keyboard |
| `TOPIC` | `/rov/input/keyboard` | Topik tujuan |

### `rovros/rovros/rov_camera.py`

| Konstanta | Default | Efek |
|---|---|---|
| `CAMERA_INDEX` | `0` | Index device kamera (`/dev/video0`) |
| `WIDTH, HEIGHT` | `1920, 1080` | Resolusi capture |
| `FPS` | `30` | Frame rate |
| `WINDOW_NAME` | `'ROV Camera'` | Judul jendela OpenCV |

### `rovros/rovros/rov_depth.py`

| Konstanta | Default | Efek |
|---|---|---|
| `WATER_DENSITY` | `1025.0` kg/m³ | Densitas air laut (pakai `1000` untuk air tawar) |
| `GRAVITY` | `9.81` m/s² | Percepatan gravitasi |

### `scripts/script_mavrouter.sh`

| Variabel | Default | Efek |
|---|---|---|
| `DEVICE` | `/dev/ttyACM0` | Port serial Pixhawk |
| `BAUD` | `57600` | Baud rate serial |
| `QGC` | `127.0.0.1:14550` | Endpoint QGroundControl |
| `CONTROL` | `127.0.0.1:14551` | Endpoint `control_node` |
| `DEPTH` | `127.0.0.1:14552` | Endpoint `depth_node` |
| `ATTITUDE` | `127.0.0.1:14553` | Endpoint `att_node` |

> Jika port endpoint diubah di script router, **ubah juga** string koneksi yang
> sesuai di `rov_control.py`, `rov_depth.py`, dan `rov_att.py`.

---

## 10. Troubleshooting

| Gejala | Kemungkinan Penyebab | Solusi |
|---|---|---|
| `ERROR: mavlink-routerd belum terinstall!` | Package `mavlink-router` belum ada | `sudo apt install mavlink-router` |
| `ERROR: Pixhawk (/dev/ttyACM0) tidak terdeteksi!` | Kabel USB lepas, atau device muncul sebagai `ttyACM1` | Cek `ls /dev/ttyACM*`, lalu sesuaikan `DEVICE` di script |
| `ERROR: mavlink-routerd sudah berjalan!` | Service atau proses lain memegang device | `sudo systemctl stop mavlink-router.service` atau `sudo pkill mavlink-routerd` |
| `control_node` berhenti di `Waiting for Pixhawk heartbeat...` | Router belum jalan, atau port `14551` salah | Pastikan `script_mavrouter.sh` sudah jalan dan tidak ada error |
| `FAILSAFE=ACTIVE` terus-menerus | Belum ada paket input dari PC operator | Kirim JSON ke port `5005`/`5006` secara kontinyu (≥ 20 Hz) |
| `[JOYSTICK] WAITING` di log | Paket UDP tidak sampai | Cek IP Jetson, firewall (`sudo ufw allow 5005/udp`), dan subnet PC-Jetson |
| `Invalid JSON received` | Format payload salah (kutip, koma berlebih) | Validasi JSON, kirim sebagai `application/json` satu baris |
| `LINK=LOST` | Koneksi serial Pixhawk terputus saat runtime | Cek kabel USB, restart router + `control_node` |
| `Cannot open camera` | Kamera tidak terpasang atau index salah | `ls /dev/video*`, sesuaikan `CAMERA_INDEX` |
| Kamera jalan tapi tidak ada jendela | Jetson headless / tidak ada `DISPLAY` | Comment node `camera_node` di launch, atau forward X11 |
| `Mode ALT_HOLD not available on Pixhawk` | Frame type Pixhawk bukan ROV/submarine | Set frame type yang mendukung `ALT_HOLD` lewat QGC |
| Build gagal: `rov_msgs` tidak ditemukan | `rov_msgs` belum ter-build sebelum `rovros` | `colcon build --symlink-install` ulang dari root workspace |
| `ros2 launch` gagal: package tidak ditemukan | Workspace belum di-source | `source install/setup.bash` di terminal tersebut |

### Log dan diagnostik

```bash
# Lihat semua node yang hidup
ros2 node list

# Cek apakah node tertentu publish
ros2 topic hz /rov/control/command

# Lihat log dari launch
ros2 launch rov_startup rov_joystick.launch.py --screen

# Debug koneksi MAVLink langsung (tanpa ROS)
python3 -c "
from pymavlink import mavutil
m = mavutil.mavlink_connection('127.0.0.1:14551')
m.wait_heartbeat()
print('Heartbeat OK:', m.target_system, m.target_component)
"

# Log colcon build
cat log/latest_build/rovros/stdout_stderr.log
```

---

## 11. Known Issues

Catatan untuk pengembangan selanjutnya (belum diperbaiki):

1. **`rov_startup.launch.py` adalah template lama.**
   File ini tidak menjalankan `failsafe_node`, sehingga topik
   `/rov/control/command` tidak akan pernah terisi dan `control_node` akan selalu
   masuk failsafe. Ia juga memakai `output='log'` dan `name=` berbeda dari dua
   launch lainnya. **Gunakan `rov_joystick.launch.py` atau
   `rov_keyboard.launch.py`**, atau perbaiki file ini agar sama isinya.

2. **Metadata package masih placeholder.**
   `package.xml` di ketiga package masih berisi
   `TODO: Package description` dan `TODO: License declaration`. Deskripsi dan
   lisensi perlu diisi sebelum rilis.

3. **Dependency tidak lengkap di `package.xml`.**
   `pymavlink`, `opencv-python`, dan `numpy` dipakai di kode tetapi belum
   dideklarasikan sebagai `exec_depend`, sehingga `rosdep install` tidak akan
   memasangnya otomatis.

4. **Beberapa komentar merujuk path script yang salah.**
   Komentar di `rov_att.py`, `rov_depth.py`, dan `rov_control.py` menyebut
   `scripts/start_mavlink_router.sh`, padahal nama file sebenarnya adalah
   `scripts/script_mavrouter.sh`.

5. **Test linter `rov_startup` masih template.**
   `test_copyright.py` di-skip, dan belum ada test untuk package `rovros`
   maupun `rov_msgs`.

6. **Belum ada dukungan video streaming ke PC operator.**
   `rov_camera.py` hanya menampilkan jendela lokal, sehingga hanya berguna di
   Jetson yang punya monitor. Untuk operasi headless, video perlu di-stream
   (mis. GStreamer/UDP) ke PC operator.

---

## Lisensi

Belum ditentukan — lihat `TODO: License declaration` pada masing-masing
`package.xml`.

## Repository

<https://github.com/Project-ROV-ADB-DIKE/src>
