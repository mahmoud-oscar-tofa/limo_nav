#!/usr/bin/env bash
# Developers, not the robot: refresh vendor/ with the packages from their branches, so this folder
# alone builds the robot image. Then commit vendor/ on this branch; the robot gets it with git pull.
#
#   bash sync.sh               from origin/<branch> (fetched first)
#   bash sync.sh --ref local   from the local branches
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(git -C "$HERE" rev-parse --show-toplevel)
REF=origin
[ "${1:-}" = --ref ] && REF=$2

PACKAGES=(limo_safety limo_mapping limo_nav2 limo_teleop limo_vln_adapter target_search mission_control
          object_detection object_localization)
# the connector server, under its old or new branch and folder name (onboard -> connector rename)
SERVERS=(source-connector-server:source/connector/server source-connector-server:source/onboard/server
         source-onboard-server:source/connector/server source-onboard-server:source/onboard/server)
TESTING=testing-limo_navigation:testing/limo_navigation

[ "$REF" = origin ] && { git -C "$REPO" fetch --quiet origin || echo "warning: fetch failed, using the last fetch"; }
ref() { [ "$REF" = local ] && echo "$1" || echo "$REF/$1"; }
exists() { git -C "$REPO" cat-file -e "$(ref "$1"):$2" 2>/dev/null; }
take() {  # take <branch> <folder> <destination under vendor/>
  exists "$1" "$2" || { echo "missing: $2 on $(ref "$1")"; exit 1; }
  mkdir -p "$NEW/$3"
  git -C "$REPO" archive "$(ref "$1")" "$2" | tar -x -C "$NEW/$3" --strip-components=$(($(tr -cd / <<< "$2" | wc -c) + 1))
  echo "$3  $(ref "$1") $(git -C "$REPO" rev-parse --short "$(ref "$1")")" | tee -a "$NEW/VERSIONS"
}

NEW=$(mktemp -d)
trap 'rm -rf "$NEW"' EXIT
for p in "${PACKAGES[@]}"; do take "source-$p" "source/$p" "ws/src/$p"; done
server=''
for s in "${SERVERS[@]}"; do exists "${s%%:*}" "${s#*:}" && { server=$s; break; }; done
[ -n "$server" ] || { echo "missing: the connector server (${SERVERS[*]})"; exit 1; }
take "${server%%:*}" "${server#*:}" server
take "${TESTING%%:*}" "${TESTING#*:}" testing
rm -rf "$NEW"/server/tests "$NEW"/server/*.http "$NEW"/testing/results "$NEW"/testing/rviz

rm -rf "$HERE/vendor"
mv "$NEW" "$HERE/vendor"
trap - EXIT
echo "vendor/ updated; commit it:  git add vendor && git commit -m \"build: vendor packages for the robot image\""
