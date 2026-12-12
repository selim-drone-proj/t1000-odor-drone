#!/usr/bin/env bash
# One-time host setup for PX4 telemetry + QGroundControl on Ubuntu 24.04.
# Run with:  sudo bash ~/drone_ws/scripts/host_setup.sh
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
  echo "sudo 로 실행하세요: sudo bash $0" >&2; exit 1
fi
TARGET_USER="${SUDO_USER:-$(logname)}"

echo "[1/4] '$TARGET_USER' 를 dialout 그룹에 추가 (시리얼 포트 접근 권한)"
usermod -aG dialout "$TARGET_USER"

echo "[2/4] brltty / modemmanager 제거 (USB-시리얼 텔레메트리를 가로채는 문제 방지)"
apt-get remove -y brltty modemmanager || true

echo "[3/4] QGroundControl 실행에 필요한 라이브러리 설치"
apt-get update
apt-get install -y \
  libfuse2t64 \
  gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl \
  libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor0 \
  x11-xserver-utils

echo "[4/4] udev 규칙: 텔레메트리/Pixhawk 장치 권한 + 고정 심볼릭 링크"
cat > /etc/udev/rules.d/99-px4-telemetry.rules <<'EOF'
# Pixhawk (PX4 bootloader / FMU USB)
SUBSYSTEM=="tty", ATTRS{idVendor}=="26ac", MODE="0666", SYMLINK+="pixhawk"
# Common USB-serial chips used by telemetry radios (FTDI, CP210x, CH340)
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", MODE="0666", SYMLINK+="telemetry"
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", MODE="0666", SYMLINK+="telemetry"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", MODE="0666", SYMLINK+="telemetry"
EOF
udevadm control --reload-rules && udevadm trigger

echo
echo "완료. dialout 그룹 적용을 위해 로그아웃 후 다시 로그인(또는 재부팅)하세요."
