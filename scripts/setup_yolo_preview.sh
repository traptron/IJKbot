#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
venv="$repo_root/.venv-yolo"

if [[ ! -x "$venv/bin/python" ]]; then
  python3 -m venv --system-site-packages "$venv"
fi
"$venv/bin/python" -m pip install -r "$repo_root/tools/ijk/web/requirements.txt" -r "$repo_root/tools/ijk/web/requirements-yolo.txt"
"$venv/bin/python" -c 'import aiohttp, PIL, pydantic, ultralytics; print("YOLO preview ready")'
