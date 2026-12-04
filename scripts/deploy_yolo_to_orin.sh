#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
host="${1:?Укажите IP Orin (например, 10.42.1.2)}"
model="${2:-$repo_root/models/victim_trial/best.onnx}"
user="${IJK_ROBOT_USER:-orin}"
remote_ws="${IJK_REMOTE_WS:-/home/orin/IJKbot}"
preview_ws="$remote_ws-yolo-preview"
port="${IJK_SSH_PORT:-22}"
remote_model="$remote_ws/models/victim_trial/best.onnx"

if [[ ! -f "$model" ]]; then
  echo "Файл модели не найден: $model" >&2
  exit 1
fi
if [[ "${model##*.}" != onnx ]]; then
  echo "Для бортового OpenCV-превью нужен файл .onnx" >&2
  exit 1
fi

ssh_opts=(-o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=accept-new -p "$port")
scp_opts=(-o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=accept-new -P "$port")
if [[ -n "${IJK_SSH_IDENTITY_FILE:-}" ]]; then
  ssh_opts+=(-o IdentitiesOnly=yes -o IdentityAgent=none -i "$IJK_SSH_IDENTITY_FILE")
  scp_opts+=(-o IdentitiesOnly=yes -o IdentityAgent=none -i "$IJK_SSH_IDENTITY_FILE")
fi

local_hash="$(sha256sum "$model" | cut -d' ' -f1)"
remote_hash="$(ssh "${ssh_opts[@]}" "$user@$host" "sha256sum '$remote_model' 2>/dev/null || true" | cut -d' ' -f1)"
if [[ "$local_hash" != "$remote_hash" ]]; then
  ssh "${ssh_opts[@]}" "$user@$host" "mkdir -p '$remote_ws/models/victim_trial'"
  scp "${scp_opts[@]}" "$model" "$user@$host:$remote_model"
  remote_hash="$(ssh "${ssh_opts[@]}" "$user@$host" "sha256sum '$remote_model'" | cut -d' ' -f1)"
fi
if [[ "$local_hash" != "$remote_hash" ]]; then
  echo 'Контрольные суммы модели не совпали' >&2
  exit 1
fi
echo "Модель установлена на Orin: $remote_model ($remote_hash)"

# Keep the robot's working tree intact: build the preview in its own ROS overlay.
ssh "${ssh_opts[@]}" "$user@$host" "mkdir -p '$preview_ws'"
git -C "$repo_root" archive HEAD src/vision | gzip -1 | \
  ssh "${ssh_opts[@]}" "$user@$host" "tar -xz -C '$preview_ws'"
ssh "${ssh_opts[@]}" "$user@$host" \
  "bash -lc 'set -e; source /opt/ros/jazzy/setup.bash; source \"$remote_ws/install/setup.bash\"; cd \"$preview_ws\"; colcon build --packages-select vision --symlink-install --event-handlers console_direct+'"
echo "Бортовой ROS-пакет vision собран: $preview_ws/install"

if ! ssh "${ssh_opts[@]}" "$user@$host" \
  "PYTHONPATH='$preview_ws/python' python3 -c 'import cv2; assert cv2.__version__ == \"4.14.0\"'" 2>/dev/null; then
  wheel_cache="${XDG_CACHE_HOME:-$HOME/.cache}/ijkbot/orin-wheels"
  mkdir -p "$wheel_cache"
  python3 -m pip download --only-binary=:all: --no-deps \
    --platform manylinux_2_17_aarch64 --python-version 312 --implementation cp --abi cp312 \
    -d "$wheel_cache" 'opencv-python-headless==4.14.0.94'
  wheel="$(find "$wheel_cache" -maxdepth 1 -name 'opencv_python_headless-4.14.0.94-*aarch64.whl' -print -quit)"
  if [[ -z "$wheel" ]]; then
    echo 'Не найден пакет OpenCV для Orin' >&2
    exit 1
  fi
  scp "${scp_opts[@]}" "$wheel" "$user@$host:/tmp/"
  ssh "${ssh_opts[@]}" "$user@$host" \
    "python3 -m pip install --no-deps --target '$preview_ws/python' '/tmp/${wheel##*/}'"
fi
echo "OpenCV для YOLO готов в $preview_ws/python"
