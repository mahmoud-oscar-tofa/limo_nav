#!/bin/bash
# Starts the connector server with the jobs (safety and teleop start with it). Extra arguments go
# to limo_server, e.g. `docker compose run --rm limo --watchdog 5`.
set -e

if [ -z "$LIMO_TOKEN" ]; then
  echo "LIMO_TOKEN is not set: put LIMO_TOKEN=<secret> in .env next to compose.yaml" >&2
  echo "(without a token anyone on the network could drive the robot)" >&2
  exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
source /opt/limo/ws/install/setup.bash

# Fast DDS discovery server (ROS_DISCOVERY_SERVER=127.0.0.1:11811): the lab container's main process.
# Never start one here: the lab container could not take the port any more and would stop at once.
# /proc/net/udp lists the robot's sockets (network: host), also those of other containers.
if [[ "${ROS_DISCOVERY_SERVER:-}" =~ :([0-9]+)$ ]]; then
  if grep -qi ":$(printf '%04X' "${BASH_REMATCH[1]}") " /proc/net/udp; then
    echo "discovery server on port ${BASH_REMATCH[1]}: found"
  else
    echo "WARNING: no discovery server on port ${BASH_REMATCH[1]}: start the lab container (./start.sh)."
    echo "ROS nodes here find nothing until it runs; they connect by themselves once it does."
  fi
fi

mkdir -p /data/maps /data/results
# goals.yaml is yours to edit: copied once. jobs.yaml comes from the image, unless you put your own
# in /data (then image updates no longer change your jobs; delete it to go back).
[ -f /data/goals.yaml ] || cp /opt/limo/goals_example.yaml /data/goals.yaml
JOBS=/opt/limo/jobs.yaml
[ -f /data/jobs.yaml ] && JOBS=/data/jobs.yaml

echo "limo_server on port $LIMO_PORT, ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}, jobs $JOBS"
# exec: the server gets docker's stop signal itself and halts every job before the container ends
exec python3 -m limo_server --backend ros2 --host 0.0.0.0 --port "$LIMO_PORT" \
  --jobs "$JOBS" --topic cmd_vel=/nav/teleop_cmd_vel "$@"
