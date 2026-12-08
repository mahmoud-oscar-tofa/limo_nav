#!/usr/bin/env bash
# Sets up and starts the robot side; safe to run again (it only fills in what is missing).
#   bash setup.sh
# 1. docker compose plugin       4. build and start the limo container
# 2. .env with a token           5. the base driver: running? if not, start it (asks which launch file)
# 3. ROS settings copied from    6. check that /odom and /scan reach the server
#    the lab container
# The lab container (Labo_ROS_.../start.sh, image limo-lab) runs the base driver and the Fast DDS
# discovery server every ROS node on the robot registers with; it has to be running first.
# Choices are kept in .env (LIMO_DRIVER_CONTAINER, LIMO_DRIVER_LAUNCH); delete a line to be asked again.
set -euo pipefail
cd "$(dirname "$0")"

say() { printf '\n== %s\n' "$*"; }
get_env() { [ -f .env ] && sed -n "s/^$1=//p" .env | tail -1 || true; }
set_env() { touch .env; grep -v "^$1=" .env > .env.tmp || true; echo "$1=$2" >> .env.tmp; mv .env.tmp .env; }
unset_env() { [ -f .env ] || return 0; grep -v "^$1=" .env > .env.tmp || true; mv .env.tmp .env; }
ask() { local answer; read -r -p "$1" answer < /dev/tty; echo "$answer"; }

# ------------------------------------------------------------------ 1
say "1/6 docker compose"
if ! docker compose version > /dev/null 2>&1; then
  echo "installing the compose plugin for $(whoami) ..."
  mkdir -p ~/.docker/cli-plugins
  curl -fsSL "https://github.com/docker/compose/releases/latest/download/docker-compose-linux-$(uname -m)" \
    -o ~/.docker/cli-plugins/docker-compose
  chmod +x ~/.docker/cli-plugins/docker-compose
fi
docker compose version

# ------------------------------------------------------------------ 2
say "2/6 .env and token"
[ -f .env ] || cp env.example .env
if [ -z "$(get_env LIMO_TOKEN)" ]; then
  set_env LIMO_TOKEN "$(head -c 16 /dev/urandom | base64 | tr -d '/+=\n')"
  echo "new token (give it to run_irl.py on the laptop):  $(get_env LIMO_TOKEN)"
else
  echo "token is set (in .env)"
fi

# ------------------------------------------------------------------ 3
say "3/6 the lab container (base driver + discovery server)"
DRIVER=$(get_env LIMO_DRIVER_CONTAINER)
if [ -n "$DRIVER" ] && ! docker ps --format '{{.Names}}' | grep -qx "$DRIVER"; then
  echo "$DRIVER (from .env) is not running"; DRIVER=''
fi
if [ -z "$DRIVER" ]; then
  mapfile -t cands < <(docker ps --filter label=limo-lab=1 --format '{{.Names}}')     # lab containers
  [ ${#cands[@]} -gt 0 ] || mapfile -t cands < <(docker ps --format '{{.Names}}' | grep -vx limo || true)
  if [ ${#cands[@]} -eq 0 ]; then
    echo "the lab container is not running. Start it in your group folder; leaving its shell with"
    echo "exit keeps it running:"
    echo "  cd ~/Labo_ROS_<names> && ./start.sh"
    echo "then run this again."
    exit 1
  elif [ ${#cands[@]} -eq 1 ]; then
    DRIVER=${cands[0]}
  else
    for i in "${!cands[@]}"; do echo "  $((i + 1))  ${cands[$i]}"; done
    DRIVER=${cands[$(( $(ask "which container runs (or can run) the LIMO driver? ") - 1 ))]}
  fi
  set_env LIMO_DRIVER_CONTAINER "$DRIVER"
fi
echo "driver container: $DRIVER  ($(docker inspect "$DRIVER" --format 'network {{.HostConfig.NetworkMode}}'))"
[ "$(docker inspect "$DRIVER" --format '{{.HostConfig.NetworkMode}}')" = host ] || \
  echo "WARNING: it is not on the host network; ROS 2 in the limo container cannot see it. Start it with --network host."

# run a command in the driver's container with its normal shell setup (ROS sourced by its .bashrc)
in_driver() { timeout "${2:-20}" docker exec "$DRIVER" bash -ic "$1" 2> /dev/null || true; }

# its settings: from docker run -e (inspect), then whatever its shell adds
driver_env="$(docker inspect "$DRIVER" --format '{{range .Config.Env}}{{println .}}{{end}}')
$(in_driver env)"
for key in ROS_DOMAIN_ID ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY \
           RMW_IMPLEMENTATION; do
  value=$(sed -n "s/^$key=//p" <<< "$driver_env" | tail -1)
  if [ -n "$value" ]; then set_env "$key" "$value"; echo "  $key=$value"; else unset_env "$key"; fi
done
case "$(get_env RMW_IMPLEMENTATION)" in
  ''|rmw_fastrtps_cpp) ;;
  *) echo "WARNING: the driver uses $(get_env RMW_IMPLEMENTATION); the limo image only has Fast DDS (rmw_fastrtps_cpp)" ;;
esac

# ------------------------------------------------------------------ 4
say "4/6 build and start the limo container (the first build takes a while)"
docker compose up -d --build
echo "waiting for the server ..."
for _ in $(seq 1 60); do curl -fs -m 2 "http://127.0.0.1:${LIMO_PORT:-8000}/health" > /dev/null && break; sleep 2; done
curl -fs -m 2 "http://127.0.0.1:${LIMO_PORT:-8000}/health" || { echo "the server does not answer: docker compose logs"; exit 1; }
echo

# ------------------------------------------------------------------ 5
say "5/6 the base driver"
# a publisher, not only a topic name: the limo container's own subscriptions list /odom too
has_odom() { in_driver "ros2 topic info /odom" 30 | grep -qE "Publisher count: [1-9]"; }
if has_odom; then
  echo "the driver publishes /odom"
else
  LAUNCH=$(get_env LIMO_DRIVER_LAUNCH)
  if [ -z "$LAUNCH" ] && in_driver "ros2 pkg prefix limo_lab" 30 | grep -q /; then
    LAUNCH="limo_lab robot.launch.py"        # the lab's robot drivers (README of the lab folder)
  fi
  if [ -z "$LAUNCH" ]; then
    echo "nobody publishes /odom (the driver is not running): looking for its launch files in $DRIVER ..."
    # LIMO / AgileX packages, without this project's own ones
    mapfile -t launches < <(in_driver 'for p in $(ros2 pkg list | grep -iE "limo|agilex" | grep -vxE "limo_(safety|mapping|nav2|teleop|vln_adapter|sim|sim_tools)"); do
        d=$(ros2 pkg prefix $p)/share/$p/launch; [ -d "$d" ] && for f in $(ls "$d"); do echo "$p $f"; done; done' 60 \
      | grep -E '\.(py|xml|yaml)$' || true)
    if [ ${#launches[@]} -eq 0 ]; then
      echo "no LIMO launch files found in $DRIVER. Start the driver there by hand, then run this again."
      exit 1
    fi
    for i in "${!launches[@]}"; do echo "  $((i + 1))  ros2 launch ${launches[$i]}"; done
    choice=$(ask "which one starts the base (wheels, LiDAR)? number, or Enter to skip: ")
    [ -n "$choice" ] || { echo "skipped: start the driver yourself, then run this again"; exit 1; }
    LAUNCH=${launches[$((choice - 1))]}
  fi
  echo "starting in $DRIVER:  ros2 launch $LAUNCH   (log: /tmp/limo_driver.log in that container)"
  docker exec -d "$DRIVER" bash -ic "ros2 launch $LAUNCH > /tmp/limo_driver.log 2>&1"
  ok=''
  for _ in $(seq 1 15); do sleep 2; if has_odom; then ok=1; break; fi; done
  if [ -n "$ok" ]; then
    set_env LIMO_DRIVER_LAUNCH "$LAUNCH"
    echo "the driver runs (remembered in .env for the next time)"
  else
    echo "still no /odom after 30 s. Its log:"
    in_driver "tail -20 /tmp/limo_driver.log"
    unset_env LIMO_DRIVER_LAUNCH
    exit 1
  fi
fi

# ------------------------------------------------------------------ 6
say "6/6 does the data reach the limo server?"
call() {
  curl -s -m 8 -X POST -H "Authorization: Bearer $(get_env LIMO_TOKEN)" -H 'Content-Type: application/json' \
    -d '{}' "http://127.0.0.1:${LIMO_PORT:-8000}/call/$1"
}
good=1
for f in odom scan; do
  for _ in $(seq 1 10); do r=$(call "$f"); case "$r" in *'"result"'*) break ;; esac; sleep 2; done
  case "$r" in
    *'"result"'*) echo "  $f: ok" ;;
    *) echo "  $f: $r"; good='' ;;
  esac
done
if [ -n "$good" ]; then
  echo
  echo "ready. On the laptop: python3 testing/limo_navigation/scripts/run_irl.py   (token in .env)"
else
  echo
  echo "the driver runs but its data does not reach the limo container. Compare:"
  echo "  docker exec $DRIVER bash -ic 'env | grep ROS'     and     grep ROS .env"
  echo "and look at: docker compose logs | tail -30"
  exit 1
fi
