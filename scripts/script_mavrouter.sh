#!/bin/bash

# ================================================
# ADB ROV - MAVLink Router (mode manual)
#
# Port mapping:
#   14550 -> QGC
#   14551 -> control
#   14552 -> depth
#   14553 -> attitude
#
# Tekan Ctrl+C untuk berhenti.
# ================================================

set -e

echo "ADB ROV - MAVLink Router"
echo " "

# ================================================
# CONFIG - ubah nilai di sini saja
# ================================================

DEVICE="/dev/ttyACM0"
BAUD="57600"

QGC="127.0.0.1:14550"
CONTROL="127.0.0.1:14551"
DEPTH="127.0.0.1:14552"
ATTITUDE="127.0.0.1:14553"

# ================================================
# CEK SEBELUM JALAN
# ================================================

# Cek 1: mavlink-routerd sudah terinstall?

if ! command -v mavlink-routerd > /dev/null; then
    echo "❌ ERROR: mavlink-routerd belum terinstall!"
    exit 1
fi

# Cek 2: Pixhawk sudah terpasang?

if [ ! -e "$DEVICE" ]; then
    echo "❌ ERROR: Pixhawk ($DEVICE) tidak terdeteksi!"
    exit 1
fi

# Cek 3: tidak ada mavlink-routerd lain yang sedang jalan?
# Kalau ada dua sekaligus, mereka akan berebut device dan port.

if pgrep -x mavlink-routerd > /dev/null; then
    echo "❌ ERROR: mavlink-routerd sudah berjalan!"
    echo "   Hentikan dulu dengan salah satu:"
    echo "     sudo systemctl stop mavlink-router.service"
    echo "     sudo pkill mavlink-routerd"
    exit 1
fi

# Cek 4: permission device

if ! sudo chmod 666 "$DEVICE"; then
    echo "❌ ERROR: gagal set permission pada $DEVICE"
    exit 1
fi

# ================================================
# JALANKAN ROUTER
# ================================================

echo "Connecting to Pixhawk pada $DEVICE..."
echo " "

sudo mavlink-routerd \
    -e $QGC \
    -e $CONTROL \
    -e $DEPTH \
    -e $ATTITUDE \
    $DEVICE:$BAUD

echo " "
echo "⛔ Interrupted - Communication Disconnected!"

