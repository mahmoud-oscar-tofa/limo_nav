#!/usr/bin/env bash
# Sets up and starts the whole robot side from this folder; safe to run again, and quick when
# nothing changed: an image is only rebuilt when its files changed (or it is missing), .env is only
# written when a value changes, and running containers that are up to date are left alone.
#   bash setup.sh             build what changed, start what is not running
#   bash setup.sh --rebuild   build every image again (docker's layer cache still applies)
# 1. docker compose plugin
# 2. .env: token, your user id, the robot's ROS settings (/etc/limo/robot.env, like the lab's start.sh)
# 3. the robot is free: no other lab container holds the driver / discovery server
# 4. build and start: discovery server, robot drivers (limo-lab image), depth camera, limo server + our stack,
#    and on a Jetson the VLA (LightNav-0; the first time about an hour, LIMO_VLA=off in .env leaves it out)
# 5. check that /odom and /scan reach the limo server (and the camera image: only a warning)
set -euo pipefail
cd "$(dirname "$0")"
REBUILD=''
[ "${1:-}" = --rebuild ] && REBUILD=1

say() { printf '\n== %s\n' "$*"; }
get_env() { [ -f .env ] && sed -n "s/^$1=//p" .env | tail -1 || true; }
set_env() {   # only writes .env when the value changes
  [ -f .env ] && grep -qxF "$1=$2" .env && return 0
  touch .env; grep -v "^$1=" .env > .env.tmp || true; echo "$1=$2" >> .env.tmp; mv .env.tmp .env
}
# a fingerprint of the files an image is built from (names and contents)
fingerprint() { find "$@" -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum | sha256sum | cut -c1-16; }
STAMPS=.build                   # not in git (.gitignore); survives updates

ask() { local answer; read -r -p "$1" answer < /dev/tty; echo "$answer"; }
PORT=$(get_env LIMO_PORT); PORT=${PORT:-8000}
LAB_IMAGE=$(get_env LIMO_LAB_IMAGE); LAB_IMAGE=${LAB_IMAGE:-limo-lab:jazzy}
DRIVER_IMAGE=$(get_env LIMO_DRIVER_IMAGE); DRIVER_IMAGE=${DRIVER_IMAGE:-ros2-jazzy-limo:20260929}

# ------------------------------------------------------------------ 1
say "1/5 docker compose"
if ! docker compose version > /dev/null 2>&1; then
  echo "installing the compose plugin for $(whoami) ..."
  mkdir -p ~/.docker/cli-plugins
  curl -fsSL "https://github.com/docker/compose/releases/latest/download/docker-compose-linux-$(uname -m)" \
    -o ~/.docker/cli-plugins/docker-compose
  chmod +x ~/.docker/cli-plugins/docker-compose
fi
docker compose version

# ------------------------------------------------------------------ 2
say "2/5 .env"
[ -f .env ] || cp env.example .env
if [ -z "$(get_env LIMO_TOKEN)" ]; then
  set_env LIMO_TOKEN "$(head -c 16 /dev/urandom | base64 | tr -d '/+=\n')"
  echo "new token (give it to run_irl.py on the laptop):  $(get_env LIMO_TOKEN)"
else
  echo "token is set"
fi
set_env LIMO_UID "$(id -u)"            # the driver runs as you, like in the lab container
set_env LIMO_GID "$(id -g)"
ROBOT_ENV=${LIMO_ROBOT_ENV:-/etc/limo/robot.env}
if [ -f "$ROBOT_ENV" ]; then
  # shellcheck disable=SC1090
  domain=$( (source "$ROBOT_ENV"; echo "${ROS_DOMAIN_ID:-}") )
  # shellcheck disable=SC1090
  robot=$( (source "$ROBOT_ENV"; echo "${ROBOT_NAME:-}") )
  if [ -n "$domain" ]; then set_env ROS_DOMAIN_ID "$domain"; fi
  if [ -n "$robot" ]; then set_env ROBOT_NAME "$robot"; fi
  echo "from $ROBOT_ENV: ROS_DOMAIN_ID=${domain:-?} ROBOT_NAME=${robot:-?}"
elif [ -z "$(get_env ROS_DOMAIN_ID)" ]; then
  domain=$(ask "no $ROBOT_ENV: ROS_DOMAIN_ID of this robot (Enter = 0)? ")
  set_env ROS_DOMAIN_ID "${domain:-0}"
fi
# the name the app and the laptops show: inside the container the hostname is the container id
[ -n "$(get_env LIMO_NAME)" ] || set_env LIMO_NAME "$(get_env ROBOT_NAME | grep . || hostname)"
grep -E '^(ROS_DOMAIN_ID|ROBOT_NAME|LIMO_NAME)=' .env || true

# ------------------------------------------------------------------ 3
say "3/5 is the robot free?"
docker image inspect "$LAB_IMAGE" > /dev/null 2>&1 || {
  echo "the lab image $LAB_IMAGE is not on this robot (docker images). Set LIMO_LAB_IMAGE in .env."; exit 1; }
docker image inspect "$DRIVER_IMAGE" > /dev/null 2>&1 || {
  echo "the driver image $DRIVER_IMAGE is not on this robot (docker images). Set LIMO_DRIVER_IMAGE in .env."; exit 1; }
# the school's own service (limo-jazzy@base and friends) runs the same image and holds the serial port too
mapfile -t school < <(docker ps --filter "ancestor=$DRIVER_IMAGE" --format '{{.Names}}' | grep -vx limo_driver || true)
if [ ${#school[@]} -gt 0 ]; then
  echo "running school driver container(s): ${school[*]}"
  if systemctl is-active --quiet 'limo-jazzy@*' 2>/dev/null; then
    echo "they are started by the service limo-jazzy, which starts them again: ask whoever runs the robot for"
    echo "  sudo systemctl stop 'limo-jazzy@*'"
    exit 1
  fi
  if [ "$(ask "stop them? (Y/n) ")" != n ]; then
    docker stop -t 5 "${school[@]}" > /dev/null && echo "stopped"
  else
    echo "not started"; exit 1
  fi
fi
# lab containers (label limo-lab=1) other than ours hold the serial port and the discovery port
mapfile -t others < <(docker ps --filter label=limo-lab=1 --format '{{.Names}}' | grep -vx limo_driver || true)
if [ ${#others[@]} -gt 0 ]; then
  echo "running lab container(s): ${others[*]}"
  echo "they hold the robot drivers and the discovery server; ours cannot start next to them."
  if [ "$(ask "stop them? Their files stay in their folder. (Y/n) ")" != n ]; then
    docker stop -t 5 "${others[@]}" > /dev/null && echo "stopped"
  else
    echo "not started"; exit 1
  fi
fi
if pgrep -f "lib/limo_base/limo_base" > /dev/null && ! docker ps --format '{{.Names}}' | grep -qx limo_driver; then
  echo "a limo_base driver runs outside these containers (ps aux | grep limo_base): stop it first"; exit 1
fi
echo "ok"

# ------------------------------------------------------------------ 4
say "4/5 build what changed and start (the first build takes a while: the camera driver alone ~15 min)"
mkdir -p "$STAMPS"
stale=()
check_image() {   # service, image, files it is built from
  local svc=$1 image=$2; shift 2
  local now; now=$(fingerprint compose.yaml "$@")
  if [ -n "$REBUILD" ] || ! docker image inspect "$image" > /dev/null 2>&1 \
     || [ "$(cat "$STAMPS/$svc" 2>/dev/null)" != "$now" ]; then
    stale+=("$svc"); echo "$now" > "$STAMPS/$svc.new"
  else
    echo "  $svc: image up to date"
  fi
}
check_image limo limo_robot:latest Dockerfile vendor ui jobs.yaml goals_example.yaml entrypoint.sh
check_image camera limo_camera:latest camera
if [ ${#stale[@]} -gt 0 ]; then
  echo "  building: ${stale[*]}"
  docker compose build "${stale[@]}"
  for svc in "${stale[@]}"; do mv "$STAMPS/$svc.new" "$STAMPS/$svc"; done   # only after a good build
fi
# The VLA: before the start, so that the compiler has the memory and nothing is restarted afterwards.
# Whatever goes wrong here, the robot starts without it.
setup_vla() {
  local release cuda url free
  url=$(get_env LIGHTNAV_URL)
  if [ "$(get_env LIMO_VLA)" = off ]; then echo "  vla: off (LIMO_VLA in .env)"; return 1; fi
  if [ -n "$url" ] && [ "$url" != ws://vla:8051 ]; then echo "  vla: not here, LIGHTNAV_URL is $url"; return 1; fi
  release=$(sed -n 's/^# R\([0-9]*\).*/\1/p' /etc/nv_tegra_release 2>/dev/null || true)
  case "$release" in
    35) cuda=11.4.19 ;;
    36) cuda=12.2.12 ;;
    *) echo "  vla: needs a Jetson with JetPack 5 or 6 (found: L4T ${release:-none})"; return 1 ;;
  esac
  set_env VLA_CUDA "$cuda"
  stale=()
  check_image vla limo_vla:latest vla
  if [ ${#stale[@]} -gt 0 ]; then
    if ! docker image inspect limo_vla:latest > /dev/null 2>&1; then
      free=$(df -BG --output=avail "$(docker info -f '{{.DockerRootDir}}')" | tail -1 | tr -dc 0-9)
      if [ "${free:-0}" -lt 16 ]; then echo "  vla: needs 16 GB of free disk, there is ${free:-?} GB"; return 1; fi
      echo "  vla: the first build compiles llama.cpp for the GPU, about an hour"
    fi
    docker compose build vla || { echo "  vla: the build failed"; return 1; }
    mv "$STAMPS/vla.new" "$STAMPS/vla"
  fi
  echo "  vla: looking for the model in data/models (the first time it downloads 3.3 GB)"
  docker compose run --rm --no-deps vla --download || { echo "  vla: the download failed"; return 1; }
}
if setup_vla; then
  set_env COMPOSE_PROFILES vla
  set_env LIGHTNAV_URL ws://vla:8051
  [ "$(awk '/^SwapTotal/ {print int($2 / 1048576)}' /proc/meminfo)" -ge 6 ] \
    || echo "  vla: less than 6 GB of swap. If it stops for lack of memory: README, The VLA on the robot"
else
  docker compose --profile vla rm -sf vla > /dev/null 2>&1 || true
  set_env COMPOSE_PROFILES ''
  if [ "$(get_env LIGHTNAV_URL)" = ws://vla:8051 ]; then set_env LIGHTNAV_URL ''; fi
fi
docker compose up -d            # recreates only the containers whose image or settings changed
echo "waiting for the server ..."
for _ in $(seq 1 60); do curl -fs -m 2 "http://127.0.0.1:$PORT/health" > /dev/null && break; sleep 2; done
curl -fs -m 2 "http://127.0.0.1:$PORT/health" || { echo "the server does not answer: docker compose logs limo"; exit 1; }
echo

# ------------------------------------------------------------------ 5
say "5/5 does the robot's data reach the limo server?"
call() {
  curl -s -m 8 -X POST -H "Authorization: Bearer $(get_env LIMO_TOKEN)" -H 'Content-Type: application/json' \
    -d '{}' "http://127.0.0.1:$PORT/call/$1"
}
good=1
for f in odom scan; do
  for _ in $(seq 1 30); do r=$(call "$f"); case "$r" in *'"result"'*) break ;; esac; sleep 2; done
  case "$r" in
    *'"result"'*) echo "  $f: ok" ;;
    *) echo "  $f: $r"; good='' ;;
  esac
done
# the camera is not needed to drive: a missing image is a warning
r='camera container not running'
if docker compose ps --status running --services 2>/dev/null | grep -qx camera; then
  for _ in $(seq 1 15); do r=$(call snapshot); case "$r" in *'"result"'*) break ;; esac; sleep 2; done
fi
case "$r" in
  *'"result"'*) echo "  camera: ok" ;;
  *) echo "  camera: no image yet (docker compose logs camera). Driving works; the camera view, the object"
     echo "          search and obstacles lower than the LiDAR need it." ;;
esac
# SLAM, Nav2, the detector and speech start with the server: wait until a command is carried out at once
if [ -n "$good" ]; then
  echo "  loading SLAM, Nav2, the detector and the models (1-3 min; they then stay loaded) ..."
  up=''
  for _ in $(seq 1 120); do
    case "$(call mission)" in *'"state":"IDLE"'*) up=1; break ;; esac; sleep 2
  done
  [ -n "$up" ] && echo "  missions: ready" || echo "  missions: not ready after 4 min: see Jobs on the page, or docker compose logs limo"
fi
echo
if [ -n "$good" ]; then
  echo "web page: http://$(hostname -I | awk '{print $1}'):$PORT/"
  echo "ready. On the laptop: python3 testing/limo_navigation/scripts/run_irl.py   (token: LIMO_TOKEN in .env)"
  echo "When you are done: docker compose down   (frees the robot for other groups)"
else
  echo "no data after 60 s. The driver's log:"
  docker compose logs --tail 30 driver
  exit 1
fi
