#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

export OSIR_UID="$(id -u)" OSIR_GID="$(id -g)" OSIR_HOSTNAME="$(hostname)"
if [[ -z ${XAUTHORITY:-} && -r "$HOME/.Xauthority" ]]; then
  export XAUTHORITY="$HOME/.Xauthority"
fi

docker_host=(docker --host unix:///var/run/docker.sock)
if [[ ${1:-} == windows || ${1:-} == --check-docker ]]; then
  # WSL can start this script before systemd has finished starting Docker.
  for ((attempt = 0; attempt < 20; attempt++)); do
    if "${docker_host[@]}" info >/dev/null 2>&1; then
      break
    fi
    sleep 1
  done
  if ((attempt == 20)); then
    echo "Docker is unavailable. Run Setup OSIR Dashboard.cmd and try again." >&2
    exit 1
  fi
fi

if [[ ${1:-} == --check-docker ]]; then
  exec "${docker_host[@]}" image inspect --format '{{index .RepoTags 0}}' osir-crawler:humble
fi

if [[ ${1:-} == windows ]]; then
  export OSIR_JOY_SOURCE=stdin
  exec "${docker_host[@]}" compose run --rm --no-deps --pull never -i -T dashboard
fi

export OSIR_JOY_SOURCE=linux
OSIR_INPUT_GID="$(getent group input | cut -d: -f3)"
export OSIR_INPUT_GID
exec "${docker_host[@]}" compose -f compose.yaml -f docker/compose.controller.yaml up --no-build --pull never dashboard
