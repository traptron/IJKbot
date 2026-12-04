#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
host="${1:?Укажите IP Orin}"
user="${IJK_ROBOT_USER:-orin}"
remote_ws="${IJK_REMOTE_WS:-/home/orin/IJKbot}"
model="${IJK_ICE_MODEL:-$repo_root/models/all_elements_v6_best.onnx}"
remote_model="$remote_ws/models/all_elements_v6_best.onnx"
port="${IJK_SSH_PORT:-22}"

if [[ ! -f "$model" ]]; then
  echo "Веса YOLO v6 не найдены: $model" >&2
  exit 1
fi
ssh_opts=(-o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=accept-new -p "$port")
scp_opts=(-o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=accept-new -P "$port")
if [[ -n "${IJK_SSH_IDENTITY_FILE:-}" ]]; then
  ssh_opts+=(-o IdentitiesOnly=yes -o IdentityAgent=none -i "$IJK_SSH_IDENTITY_FILE")
  scp_opts+=(-o IdentitiesOnly=yes -o IdentityAgent=none -i "$IJK_SSH_IDENTITY_FILE")
fi

target="$user@$host"
ssh "${ssh_opts[@]}" "$target" "cd '$remote_ws' && git fetch origin main && git checkout main && git merge --ff-only origin/main"
local_hash="$(sha256sum "$model" | cut -d' ' -f1)"
remote_hash="$(ssh "${ssh_opts[@]}" "$target" "sha256sum '$remote_model' 2>/dev/null || true" | cut -d' ' -f1)"
if [[ "$local_hash" != "$remote_hash" ]]; then
  ssh "${ssh_opts[@]}" "$target" "mkdir -p '$remote_ws/models'"
  scp "${scp_opts[@]}" "$model" "$target:$remote_model"
fi
remote_hash="$(ssh "${ssh_opts[@]}" "$target" "sha256sum '$remote_model'" | cut -d' ' -f1)"
if [[ "$local_hash" != "$remote_hash" ]]; then
  echo 'Контрольные суммы весов на ноутбуке и Orin не совпали' >&2
  exit 1
fi
ssh "${ssh_opts[@]}" "$target" "bash -lc 'set -e; source /opt/ros/jazzy/setup.bash; cd \"$remote_ws\"; colcon build --symlink-install --packages-up-to bringup; python3 -c \"import cv2, onnxruntime; assert hasattr(cv2, \\\"aruco\\\")\"'"
echo "Ледяная сборка установлена на Orin, модель SHA256: $remote_hash"
