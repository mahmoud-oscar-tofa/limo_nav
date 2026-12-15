#!/usr/bin/env bash
# Developers, not the robot: refresh vendor/ with the packages from their branches, so this folder
# alone builds the robot image. Then commit vendor/ on this branch; the robot gets it with git pull.
#
# vendor/LOCAL names what is developed here instead of on its own branch: sync.sh leaves that alone.
# Once such a change has been taken over on the package's branch, remove its line.
#
#   bash sync.sh               from origin/<branch> (fetched first)
#   bash sync.sh --ref local   from the local branches
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(git -C "$HERE" rev-parse --show-toplevel)
REF=origin
[ "${1:-}" = --ref ] && REF=$2

PACKAGES=(limo_safety limo_mapping limo_nav2 limo_teleop limo_vln_adapter target_search mission_control
          object_detection object_localization user_tracking speech_command lightnav_robot demo_recording)
# the connector server, under its old or new branch and folder name (onboard -> connector rename)
SERVERS=(source-connector-server:source/connector/server source-connector-server:source/onboard/server
         source-onboard-server:source/connector/server source-onboard-server:source/onboard/server)
TESTING=testing-limo_navigation:testing/limo_navigation
APP=source-limo_app:source/limo_app
# the integration track's unit suites (job test_units), kept in their repository layout: some read
# fixtures from PROJECT_RECOVERY/ by relative path
SUITES=testing-integration
SUITE_PATHS=(testing/integration testing/evaluation testing/perception testing/replay
             code/edge_benchmark code/edge_deploy code/demonstrations PROJECT_RECOVERY)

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
# The package.xml files alone (and the ignore markers rosdep honours): the image installs the
# dependencies from them before the code comes in, so a code change does not reinstall them
(cd "$NEW/ws/src" && find . \( -name package.xml -o -name COLCON_IGNORE -o -name AMENT_IGNORE \
   -o -name CATKIN_IGNORE \) -exec install -D -m 644 {} "$NEW/deps/{}" \;)
server=''
for s in "${SERVERS[@]}"; do exists "${s%%:*}" "${s#*:}" && { server=$s; break; }; done
[ -n "$server" ] || { echo "missing: the connector server (${SERVERS[*]})"; exit 1; }
take "${server%%:*}" "${server#*:}" server
take "${TESTING%%:*}" "${TESTING#*:}" testing
rm -rf "$NEW"/server/tests "$NEW"/server/*.http "$NEW"/testing/results "$NEW"/testing/rviz
if exists "$SUITES" testing/integration; then
  mkdir -p "$NEW/suites"
  git -C "$REPO" archive "$(ref "$SUITES")" "${SUITE_PATHS[@]}" | tar -x -C "$NEW/suites"
  echo "suites  $(ref "$SUITES") $(git -C "$REPO" rev-parse --short "$(ref "$SUITES")")" | tee -a "$NEW/VERSIONS"
else
  mkdir -p "$NEW/suites"; echo "warning: no $(ref "$SUITES"): test_units runs our package suites only"
fi

# The app's web build, served by the connector at /app/. Needs Flutter on this machine; without it the
# last vendored build is kept. CanvasKit (37 MB) is left out: browsers load it from Google's CDN.
if command -v flutter > /dev/null; then
  take "${APP%%:*}" "${APP#*:}" app_src > /dev/null
  (cd "$NEW/app_src" && flutter pub get > /dev/null && MSYS_NO_PATHCONV=1 flutter build web --release --base-href /app/ > /dev/null)
  mkdir -p "$NEW/app"
  cp -r "$NEW/app_src/build/web/." "$NEW/app/"
  rm -rf "$NEW/app/canvaskit" "$NEW/app_src"
  echo "app  $(ref "${APP%%:*}") $(git -C "$REPO" rev-parse --short "$(ref "${APP%%:*}")") (web build)" | tee -a "$NEW/VERSIONS"
elif [ -d "$HERE/vendor/app" ]; then
  cp -r "$HERE/vendor/app" "$NEW/app"; echo "warning: no flutter here, keeping the vendored app build"
else
  mkdir -p "$NEW/app"; echo "warning: no flutter here and no app build: /app/ will not be served"
fi

# What was changed here stays as it is (paths under vendor/, one per line, # = comment)
if [ -f "$HERE/vendor/LOCAL" ]; then
  while read -r p; do
    p=${p%%#*}; p=${p%"${p##*[![:space:]]}"}
    [ -n "$p" ] || continue
    rm -rf "${NEW:?}/$p"; mkdir -p "$(dirname "$NEW/$p")"
    cp -r "$HERE/vendor/$p" "$NEW/$p"
    echo "$p  kept: developed on this branch (vendor/LOCAL)" | tee -a "$NEW/VERSIONS"
  done < "$HERE/vendor/LOCAL"
  cp "$HERE/vendor/LOCAL" "$NEW/LOCAL"
  # their dependencies, from the package.xml files that were kept
  rm -rf "$NEW/deps"
  (cd "$NEW/ws/src" && find . \( -name package.xml -o -name COLCON_IGNORE -o -name AMENT_IGNORE \
     -o -name CATKIN_IGNORE \) -exec install -D -m 644 {} "$NEW/deps/{}" \;)
fi

rm -rf "$HERE/vendor"
mv "$NEW" "$HERE/vendor"
trap - EXIT
echo "vendor/ updated; commit it:  git add vendor && git commit -m \"build: vendor packages for the robot image\""
