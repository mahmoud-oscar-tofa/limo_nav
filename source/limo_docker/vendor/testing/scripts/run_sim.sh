#!/usr/bin/env bash
# Run the whole navigation side in the simulation with one command.
#
#   scripts/run_sim.sh connect [--port 8010] [--sim "<sim args>"] [--gazebo] [--headless]
#       The simulated robot behind the same connector as the real one: limo_server with sim_jobs.yaml
#       (same jobs as the robot's), on http://127.0.0.1:<port>. Then, on the laptop:
#         python scripts/run_tests.py --sim
#       the same test client as for the real robot. Ctrl+C stops the server and the whole sim.
#
#   scripts/run_sim.sh mission [--target bottle] [--map <map>] [--sim "<sim args>"] [--gazebo] [--headless]
#       Start the sim, the stand-ins (limo_sim_tools) and the full stack (limo_mission.launch.py),
#       optionally send a target, and print the mission states. Ctrl+C stops everything.
#
#   scripts/run_sim.sh test [safety|map|nav|search|mission|keepup|all ...] [--runs N] [--sim "<sim args>"] [--label <name>]
#       Run automated tests one after another, each with a fresh sim. Results go to results/,
#       a summary to results/summary_<label>.txt, logs to ~/limo_sim_logs/<time>/.
#       "map" saves ~/limo_maps/small_house/small_house, which nav, search, mission and keepup use.
#
# What you see: RViz opens for every test (map, costmaps, planned path, safety zones, the robot and,
# in purple, where it really is), and the terminal shows a live log (scripts/live_log.py): a status
# line every second and every event as it happens (also in <logs>/live.log).
#   --gazebo    also open the Gazebo window (heavy: slows the sim)
#   --headless  no RViz (fastest; the live log still runs)
#
# Examples:
#   scripts/run_sim.sh mission --target bottle
#   scripts/run_sim.sh test all
#   scripts/run_sim.sh test safety nav --sim "track_scale:=0.8" --label track0.8
#
# Every run uses its own Gazebo partition (GZ_PARTITION), so a Gazebo server left over from an
# earlier run cannot mix into this one. Tests also use their own ROS domain (default 42), so they do
# not disturb a sim you have open; set --domain to change it.
set -u

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)        # testing/limo_navigation
WS=${LIMO_WS:-$HOME/limo_ws}
MAP=$HOME/limo_maps/small_house/small_house
MODE=${1:-}; shift || true
TESTS=() TARGET='' GAZEBO=false VIEW=true SIM_ARGS='' RUNS='' LABEL='' DOMAIN='' PORT=8010

while [ $# -gt 0 ]; do
  case $1 in
    --target) TARGET=$2; shift ;;
    --map) MAP=$2; shift ;;
    --gazebo|--gui) GAZEBO=true ;;
    --headless) VIEW=false ;;
    --sim) SIM_ARGS=$2; shift ;;
    --runs) RUNS=$2; shift ;;
    --label) LABEL=$2; shift ;;
    --domain) DOMAIN=$2; shift ;;
    --port) PORT=$2; shift ;;
    safety|map|nav|search|mission|keepup|all) TESTS+=("$1") ;;
    *) echo "unknown argument: $1"; sed -n '2,/^set -u/{/^#/p}' "$0"; exit 2 ;;
  esac
  shift
done
case $MODE in mission|test|connect) ;; *) sed -n '2,/^set -u/{/^#/p}' "$0"; exit 2 ;; esac

# ---------------------------------------------------------------- environment

set +u                                                       # ROS's setup files use unset variables
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash" || { echo "build $WS first (colcon build --symlink-install)"; exit 1; }
set -u
if ! ros2 pkg prefix nav2_bringup > /dev/null 2>&1; then
  E=$HOME/ros_extra/opt/ros/jazzy          # unpacked without root, until the apt install is done
  if [ -d "$E" ]; then
    export AMENT_PREFIX_PATH=$E:$AMENT_PREFIX_PATH PATH=$E/bin:$PATH \
      PYTHONPATH=$E/lib/python3.12/site-packages:$PYTHONPATH \
      LD_LIBRARY_PATH=$E/lib:$E/lib/x86_64-linux-gnu:$HOME/ros_extra/usr/lib/x86_64-linux-gnu:$HOME/ros_extra/usr/lib:$LD_LIBRARY_PATH
  else
    echo "Nav2 is missing: sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-twist-mux"
    exit 1
  fi
fi
export GZ_PARTITION=limo_run_$$
# Gazebo's own transport only on this machine: under WSL2 it otherwise picks another network card and
# service replies get lost ("Host unreachable"), e.g. a scene that put the box down reports it did not
export GZ_IP=${GZ_IP:-127.0.0.1}
# ROS discovery only on this machine (the client talks to the connector over HTTP). With SUBNET, WSL2
# (mirrored networking, VPN / Wi-Fi adapters) lost part of the graph after a while: new nodes saw
# no /tf, /clock or the mission's topics. LIMO_DISCOVERY=SUBNET to see the sim from another machine;
# a terminal that should see the sim's topics needs the same ROS_AUTOMATIC_DISCOVERY_RANGE.
export ROS_AUTOMATIC_DISCOVERY_RANGE=${LIMO_DISCOVERY:-LOCALHOST}
# Rendering on the GPU: under WSL2 OpenGL otherwise runs on the CPU (llvmpipe). Gazebo renders the
# LiDAR and the camera, so on the CPU it took 600 % CPU and ran at 0.36x real time (Nav2's control
# loop fell to 4 Hz, TF lookups failed); through d3d12 on the GPU: 75 % CPU, 1.0x. LIMO_SIM_GPU=false
# for the CPU again (no GPU, or a driver problem).
if [ -e /dev/dxg ] && [ "${LIMO_SIM_GPU:-true}" = true ]; then
    export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
    export MESA_D3D12_DEFAULT_ADAPTER_NAME=${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}   # the dedicated GPU, not the integrated one
fi
# Fast DDS over UDP only, no shared memory: with the sim, Nav2 and the tests on one busy machine its
# shared-memory transport lost wake-ups: bt_navigator took a goal and only acted on it (and on the
# cancel) when the next message came in, and lifecycle services did not answer. LIMO_DDS_TRANSPORTS=DEFAULT
# brings it back.
export FASTDDS_BUILTIN_TRANSPORTS=${LIMO_DDS_TRANSPORTS:-UDPv4}
if [ "$MODE" != mission ]; then export ROS_DOMAIN_ID=${DOMAIN:-42}; elif [ -n "$DOMAIN" ]; then export ROS_DOMAIN_ID=$DOMAIN; fi
LOGS=$HOME/limo_sim_logs/$(date +%Y%m%d_%H%M%S)
mkdir -p "$LOGS" "$HERE/results"
SEARCH_POINTS=$(ros2 pkg prefix target_search)/share/target_search/config/search_points_small_house.yaml
LABEL=${LABEL:-$(echo "${SIM_ARGS:-default}" | tr -c 'a-zA-Z0-9.\n' '_' | sed 's/_*$//')}
echo "logs: $LOGS   ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}   GZ_PARTITION=$GZ_PARTITION"
exec 3>&1   # the terminal: the live log goes here (and to live.log), not into the summary

# ---------------------------------------------------------------- process handling

PIDS=()
start() {  # start <log name> <command...>: own process group, so it can be stopped as a whole
  setsid "${@:2}" > "$LOGS/$1.log" 2>&1 < /dev/null &
  PIDS+=($!)
}
stop_all() {
  for p in "${PIDS[@]}"; do kill -INT -- -"$p" 2>/dev/null; done
  sleep 5
  for p in "${PIDS[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done
  # anything else of this run's partition (e.g. a Gazebo server that outlived its launch)
  for d in /proc/[0-9]*; do
    [ "${d#/proc/}" = "$$" ] && continue
    { tr '\0' '\n' < "$d/environ"; } 2>/dev/null | grep -qx "GZ_PARTITION=$GZ_PARTITION" || continue  # other users' processes: no access
    case $(cat "$d/comm" 2>/dev/null) in bash|sh) continue ;; esac
    kill -KILL "${d#/proc/}" 2>/dev/null
  done
  PIDS=()
}
# HUP too: closing the terminal must also stop the sim (setsid keeps it alive otherwise)
# Further Ctrl+C while stopping are ignored: they would cut the cleanup short and leave the sim running.
trap 'trap "" INT TERM HUP; echo; echo "stopping (takes ~10 s)..."; stop_all; exit 130' INT TERM HUP

clean_orphans() {  # processes of earlier runs whose run_sim.sh is gone (partition limo_run_<its pid>)
  local n=0 d p
  for d in /proc/[0-9]*; do
    p=$({ tr '\0' '\n' < "$d/environ"; } 2>/dev/null | sed -n 's/^GZ_PARTITION=limo_run_//p')
    [ -n "$p" ] && [ "$p" != "$$" ] && ! kill -0 "$p" 2>/dev/null || continue
    kill -KILL "${d#/proc/}" 2>/dev/null && n=$((n + 1))
  done
  [ $n -gt 0 ] && echo "stopped $n processes left over from an earlier run"
}
clean_orphans

wait_topic() {  # wait_topic <topic> <timeout s>
  timeout "$2" bash -c "until ros2 topic echo --once $1 > /dev/null 2>&1; do sleep 2; done" \
    || { echo "FAIL: no $1 after $2 s (see $LOGS)"; return 1; }
}
wait_active() {  # wait_active <lifecycle node> <timeout s>
  # Not "ros2 lifecycle get": it finds the node through the daemon's graph cache, which on a busy
  # machine can miss a node that is up and active. A service call waits for the service itself.
  timeout "$2" bash -c "until ros2 service call $1/get_state lifecycle_msgs/srv/GetState 2>/dev/null | grep -q \"label='active'\"; do sleep 2; done" \
    || { echo "FAIL: $1 not active after $2 s (see $LOGS)"; return 1; }
}

sim() {  # sim <x> <y> <yaw> [<RViz fixed frame>]: the sim, then RViz and the live log
  start sim ros2 launch limo_sim sim.launch.py gui:=$GAZEBO rviz:=false odom:=limo x:=$1 y:=$2 yaw:=$3 $SIM_ARGS
  wait_topic /scan 300 || return 1
  local frame=${4:-map}
  view "$frame"
  # the true pose is only in the map frame when the map starts at the spawn (0, 0, 0)
  live "$( [ "$frame" = map ] && echo map )"
}
view() {  # view <fixed frame>: RViz with the test view (rviz/tests.rviz)
  [ "$VIEW" = true ] || return 0
  start rviz ros2 run rviz2 rviz2 -d "$HERE/rviz/tests.rviz" -f "$1" --ros-args -p use_sim_time:=true
}
live() {  # live <true-pose frame or ''>: scripts/live_log.py to the terminal and live.log
  setsid bash -c 'cd "$1" && python3 -u scripts/live_log.py --truth-frame "$2" --ros-args -p use_sim_time:=true 2>&1 | tee -a "$3"' \
    live "$HERE" "$1" "$LOGS/live.log" >&3 2>&1 < /dev/null &
  PIDS+=($!)
}
# test output without ROS info lines (the live log has them) and without the RESULT lines for run_tests.py
quiet() { grep --line-buffered -vE '^\[(INFO|DEBUG)\]|^RESULT '; }
safety() { start safety ros2 launch limo_safety safety.launch.py use_sim_time:=true; wait_active /collision_monitor 180; }
nav2() { start nav2 ros2 launch limo_nav2 nav2.launch.py use_sim_time:=true; wait_active /bt_navigator 300; }
localize() {
  [ -f "$MAP.posegraph" ] || { echo "FAIL: no map $MAP: run 'test map' first"; return 1; }
  start slam ros2 launch limo_mapping localization.launch.py map:="$MAP" use_sim_time:=true
  wait_topic /map 180
}
look_around() {  # the front-only LiDAR has only mapped ahead of the robot: turn once to map around it
  timeout 180 ros2 action send_goal /spin nav2_msgs/action/Spin "{target_yaw: 6.28, time_allowance: {sec: 90}}" > "$LOGS/spin.log" 2>&1
}
py() { (cd "$HERE" && python3 -u "$@" --ros-args -p use_sim_time:=true 2>&1); }   # -u: print at once, not in blocks
keep() { [ -f "$HERE/results/$1" ] && mv "$HERE/results/$1" "$HERE/results/${1%.csv}_$LABEL.csv"; }

follow_mission() {  # follow_mission <target> <timeout s>: send the target, print states until ARRIVED/FAILED
  ros2 topic pub --once /mission/target_class std_msgs/String "data: $1" > /dev/null
  local last='' end=$((SECONDS + $2))
  while [ $SECONDS -lt $end ]; do
    s=$(timeout 5 ros2 topic echo --once /mission/state --field data 2>/dev/null | head -1)
    if [ -n "$s" ] && [ "$s" != "$last" ]; then echo "  state: $s"; last=$s; fi
    case $s in ARRIVED|FAILED) echo "MISSION $1: $s"; return 0 ;; esac
    sleep 1
  done
  echo "MISSION $1: TIMEOUT in state $last"
}

# ---------------------------------------------------------------- mission mode

if [ "$MODE" = mission ]; then
  sim 0.0 0.0 0.0 || { stop_all; exit 1; }
  start stand_ins ros2 launch limo_sim_tools stand_ins.launch.py
  map_arg=()
  [ -f "$MAP.posegraph" ] && map_arg=(map:="$MAP")
  start mission ros2 launch mission_control limo_mission.launch.py use_sim_time:=true joy:=false \
    search_points:="$SEARCH_POINTS" "${map_arg[@]}"
  wait_active /bt_navigator 300 || { stop_all; exit 1; }
  echo "everything is up${map_arg:+ (localizing on $MAP)}."
  if [ -n "$TARGET" ]; then
    follow_mission "$TARGET" 1800
    echo "still running; Ctrl+C to stop"
  else
    echo "send a target:  ros2 topic pub --once /mission/target_class std_msgs/String \"data: bottle\""
    echo "Ctrl+C to stop"
  fi
  while true; do sleep 1; done
fi

# ---------------------------------------------------------------- connect mode

if [ "$MODE" = connect ]; then
  export LIMO_TESTS=$HERE LIMO_DATA=${LIMO_DATA:-$HOME/limo_sim_data} LIMO_GAZEBO=$GAZEBO LIMO_SIM_ARGS=$SIM_ARGS
  export LIMO_WS=$WS LIMO_SUITES=${LIMO_SUITES:-$(cd "$HERE/../../.." && pwd)/testing-integration}
  mkdir -p "$LIMO_DATA/maps"
  [ -f "$LIMO_DATA/goals.yaml" ] || cp "$HERE/goals_small_house.yaml" "$LIMO_DATA/goals.yaml"
  PY=''
  for p in "${LIMO_SERVER_PYTHON:-}" "$HOME/venvs/limo_server/bin/python" python3; do
    [ -n "$p" ] && "$p" -c 'import limo_server, uvicorn, yaml' 2> /dev/null && { PY=$p; break; }
  done
  if [ -z "$PY" ]; then
    echo "limo_server is not installed. Once (source/limo_docker/vendor/server of this repo, branch source-limo_docker):"
    echo "  python3 -m venv --system-site-packages ~/venvs/limo_server"
    echo "  ~/venvs/limo_server/bin/pip install -e <repo>/source/limo_docker/vendor/server"
    exit 1
  fi
  TOKEN=${LIMO_TOKEN:-sim}       # only this computer can connect (127.0.0.1)
  echo "sim connector: http://localhost:$PORT  token: $TOKEN   data: $LIMO_DATA"
  echo "test client:   python scripts/run_tests.py --sim   (Windows: py scripts\run_tests.py --sim)"
  view map
  # the server starts the sim and the safety layer itself (autostart jobs) and halts every job when
  # it stops; stop_all then clears whatever of this partition is left
  # the app (source/limo_app's web build), at http://localhost:$PORT/app/ like on the robot
  APP=${LIMO_APP_DIR:-$(cd "$HERE/../../.." && pwd)/source-limo_app/source/limo_app/build/web}
  APP_ARGS=(); [ -f "$APP/index.html" ] && { APP_ARGS=(--app "$APP"); echo "app:           http://localhost:$PORT/app/?token=$TOKEN"; }
  # the operator's page (limo_docker/ui), at http://localhost:$PORT/ui/
  UI=${LIMO_UI_DIR:-$(cd "$HERE/../.." && pwd)/ui}
  [ -f "$UI/index.html" ] && { APP_ARGS+=(--ui "$UI"); echo "page:          http://localhost:$PORT/ui/"; }
  APP_ARGS+=(--settings "${LIMO_SETTINGS:-$LIMO_DATA/settings.json}")
  "$PY" -m limo_server --backend ros2 --host 127.0.0.1 --port "$PORT" --token "$TOKEN" --name limo-sim     --no-discovery --jobs "$HERE/sim_jobs.yaml" --topic cmd_vel=/nav/teleop_cmd_vel "${APP_ARGS[@]}"
  stop_all
  exit 0
fi

# ---------------------------------------------------------------- test mode

[ ${#TESTS[@]} -eq 0 ] && TESTS=(all)
[[ " ${TESTS[*]} " == *" all "* ]] && TESTS=(safety map nav search mission keepup)
SUMMARY=$HERE/results/summary_$LABEL.txt
echo "tests: ${TESTS[*]}   variation: ${SIM_ARGS:-none}" | tee "$SUMMARY"

run_test() {
  case $1 in
  safety)   # T6: stop distance at 0.2 / 0.35 / 0.5 m/s in front of a wall
    sim -6.5 -3.0 3.14159 odom && safety || return 1    # no map here: RViz in the odom frame
    py scripts/safety_stop.py --runs "${RUNS:-5}" | quiet
    keep safety_stop.csv ;;
  map)      # T4: map the house while Nav2 drives the goal list, save the map
    sim 0.0 0.0 0.0 && safety || return 1
    start slam ros2 launch limo_mapping mapping.launch.py use_sim_time:=true
    wait_topic /map 180 && nav2 || return 1
    look_around
    py scripts/nav_goals.py goals --goals goals_small_house.yaml --speeds 0.5 | quiet
    keep nav_goals.csv && mv "$HERE/results/nav_goals_$LABEL.csv" "$HERE/results/nav_goals_mapping_$LABEL.csv"
    mkdir -p "$(dirname "$MAP")"
    ros2 run limo_mapping save_map "$(basename "$MAP")" --dir "$(dirname "$MAP")" --use-sim-time 2>&1 | grep -E "ok|FAIL|rror" ;;
  nav)      # T5 + T9: goals at both speeds on the saved map, and returns to the start
    sim 0.0 0.0 0.0 && safety && localize && nav2 || return 1
    py scripts/nav_goals.py goals --goals goals_small_house.yaml --speeds 0.5 0.35 | quiet
    keep nav_goals.csv
    py scripts/nav_goals.py return --goals goals_small_house.yaml --runs "${RUNS:-10}" | quiet
    keep nav_return.csv ;;
  search)   # T7: every demo class that is in the house, and one that is not
    sim 0.0 0.0 0.0 && safety && localize && nav2 || return 1
    start stand_ins ros2 launch limo_sim_tools stand_ins.launch.py user:=false vln:=false
    for c in bottle cup backpack laptop chair umbrella; do
      echo "search: $c"
      ros2 run target_search search_once "$c" --points "$SEARCH_POINTS" --ros-args -p use_sim_time:=true 2>&1 | quiet
    done ;;
  mission)  # T9 + T10: a found and a not-found mission
    sim 0.0 0.0 0.0 || return 1
    start stand_ins ros2 launch limo_sim_tools stand_ins.launch.py
    start mission ros2 launch mission_control limo_mission.launch.py use_sim_time:=true joy:=false \
      map:="$MAP" search_points:="$SEARCH_POINTS"
    wait_active /bt_navigator 300 || return 1
    follow_mission bottle 2400
    sleep 10
    follow_mission umbrella 2400 ;;
  keepup)   # T13: the user stops three times while being guided
    sim 0.0 0.0 0.0 || return 1
    start stand_ins ros2 launch limo_sim_tools stand_ins.launch.py auto_pauses:="4,6;14,5;24,5"
    start mission ros2 launch mission_control limo_mission.launch.py use_sim_time:=true joy:=false \
      map:="$MAP" search_points:="$SEARCH_POINTS"
    wait_active /bt_navigator 300 || return 1
    (cd "$HERE" && python3 -u scripts/keep_up.py --runs 1 --ros-args -p use_sim_time:=true > >(tee "$LOGS/keep_up.out" | quiet) 2>&1) &
    watcher=$!
    follow_mission chair 2400
    sleep 5; kill -INT $watcher 2>/dev/null; wait $watcher 2>/dev/null
    grep -E "PASS|FAIL" "$LOGS/keep_up.out"
    keep keep_up.csv ;;
  esac
}

for t in "${TESTS[@]}"; do
  echo "=== $t" | tee -a "$SUMMARY"
  # not "run_test | tee": a pipe would run it in a subshell and its PIDS would be lost for stop_all
  run_test "$t" > >(tee -a "$SUMMARY") 2>&1
  stop_all
done
echo "summary: $SUMMARY"
