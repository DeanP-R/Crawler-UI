#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

if [[ "$EUID" == 0 ]]; then
  echo "Run setup as the operator account. It uses sudo when needed." >&2
  exit 1
fi

if [[ ${1:-} == --configure-wsl ]]; then
  if [[ $(ps -p 1 -o comm=) == systemd ]]; then
    exit 0
  fi

  sudo python3 - <<'PY'
from pathlib import Path
import re

config = Path("/etc/wsl.conf")
text = config.read_text() if config.exists() else ""
boot = re.search(r"(?im)^[ \t]*\[boot\][ \t]*\n((?:(?!^[ \t]*\[)[\s\S])*)", text)
if boot:
    settings = boot[1]
    if re.search(r"(?im)^[ \t]*systemd[ \t]*=", settings):
        settings = re.sub(r"(?im)^[ \t]*systemd[ \t]*=.*$", "systemd=true", settings)
    else:
        settings = "systemd=true\n" + settings
    text = text[:boot.start(1)] + settings + text[boot.end(1):]
else:
    text = text.rstrip() + "\n\n[boot]\nsystemd=true\n"
config.write_text(text)
PY
  exit 42
fi

source /etc/os-release
if [[ "${ID:-}" != ubuntu ]]; then
  echo "This setup uses Ubuntu packages. Run it on Ubuntu or inside Ubuntu WSL2." >&2
  exit 1
fi

if ! command -v dockerd >/dev/null || ! docker compose version >/dev/null 2>&1 ||
  ! docker buildx version >/dev/null 2>&1; then
  sudo apt-get update
  if dpkg-query -W -f='${Status}' docker-ce 2>/dev/null | grep -q 'install ok installed'; then
    sudo apt-get install -y docker-compose-plugin docker-buildx-plugin
  else
    sudo apt-get install -y docker.io docker-compose-v2 docker-buildx
  fi
fi

sudo systemctl enable --now docker
operator="$(id -un)"
if ! id -nG "$operator" | tr ' ' '\n' | grep -qx docker; then
  sudo usermod -aG docker "$operator"
fi

if [[ ${1:-} != --wsl ]]; then
  sudo modprobe xpad
  sudo modprobe joydev
  printf '%s\n' xpad joydev | sudo tee /etc/modules-load.d/osir-dashboard.conf >/dev/null
fi

# Setup can build before the operator's login picks up the new Docker group.
sg docker -c 'docker --host unix:///var/run/docker.sock compose build dashboard'
echo "Dashboard image built."
if ! id -nG | tr ' ' '\n' | grep -qx docker; then
  echo "Start a new login session to pick up Docker access."
fi
