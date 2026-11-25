#!/usr/bin/env bash
set -euo pipefail

if [[ "${EUID}" -ne 0 ]]; then
    echo "请使用: sudo ./install_pi_camera_stream.sh"
    exit 1
fi

SOURCE_DIR="$(cd "$(dirname "$0")" && pwd)"
TARGET_DIR="/opt/pi-camera-recognizer"
SERVICE_USER="${SUDO_USER:-pi}"

if ! python3 -c "import cv2, numpy; from picamera2 import Picamera2"; then
    apt-get update
    apt-get install -y python3-picamera2 python3-opencv python3-numpy
fi
mkdir -p "${TARGET_DIR}"
install -m 0755 \
    "${SOURCE_DIR}/pi_camera_recognizer_stream.py" \
    "${TARGET_DIR}/pi_camera_recognizer_stream.py"

cat > /etc/systemd/system/pi-camera-recognizer.service <<EOF
[Unit]
Description=Pi camera black-white recognizer and image stream
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=${SERVICE_USER}
WorkingDirectory=${TARGET_DIR}
ExecStart=/usr/bin/python3 ${TARGET_DIR}/pi_camera_recognizer_stream.py
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable --now pi-camera-recognizer.service
echo "安装完成"
echo "状态: sudo systemctl status pi-camera-recognizer"
echo "日志: journalctl -u pi-camera-recognizer -f"
