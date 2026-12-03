#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
host="${1:?Укажите IP Orin (например, 10.42.1.2)}"
model="${2:-$repo_root/models/victim_trial/best.onnx}"
user="${IJK_ROBOT_USER:-orin}"
remote_ws="${IJK_REMOTE_WS:-/home/orin/IJKbot}"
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

ssh "${ssh_opts[@]}" "$user@$host" "mkdir -p '$remote_ws/models/victim_trial'"
scp "${scp_opts[@]}" "$model" "$user@$host:$remote_model"
local_hash="$(sha256sum "$model" | cut -d' ' -f1)"
remote_hash="$(ssh "${ssh_opts[@]}" "$user@$host" "sha256sum '$remote_model'" | cut -d' ' -f1)"
if [[ "$local_hash" != "$remote_hash" ]]; then
  echo 'Контрольные суммы модели не совпали' >&2
  exit 1
fi
echo "Модель установлена на Orin: $remote_model ($remote_hash)"
