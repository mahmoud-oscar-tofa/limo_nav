#!/usr/bin/env bash
# Inspect the built launch with no network. Physical activation requires a separate supervised session.
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
stack=$(realpath -e "${1:?Supply the private directory printed by final_prepare.sh}")
mode=${2:-inspect}
test -r "$stack/install/local_setup.bash" && test -r "$stack/nav2.yaml" || exit 2
net=(--network none)
args=(--show-args)
case "$mode" in
    inspect) ;;
    navigation)
        [[ -t 0 && $(hostname) == limo003367 ]] || exit 2
        echo 'Activates mapping, collision monitoring and Nav2 on the live graph. Requires commissioned guarded chassis, local stop, dedicated supervision and approval for this specific activation.'
        read -r -p 'Enter SUPERVISED NAVIGATION START to continue: ' approval
        [[ "$approval" == 'SUPERVISED NAVIGATION START' ]] || exit 2
        net=(--network host -it); args=() ;;
    *) exit 2 ;;
esac
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$(awk -F= '$1=="ROS_DOMAIN_ID"{print $2; exit}' /etc/limo/robot.env)}
exec docker run --rm --init --pull never --runtime runc "${net[@]}" --ipc private --read-only --cap-drop ALL \
    --security-opt no-new-privileges --user "$(id -u):$(id -g)" --pids-limit 380 --cpus 3 --memory 2g \
    --tmpfs /tmp:rw,noexec,nosuid,nodev,size=160m --env HOME=/tmp --env ROS_LOG_DIR=/tmp/roslog \
    --env ROS_DOMAIN_ID --env ROS_DISCOVERY_SERVER --env PYTHONDONTWRITEBYTECODE=1 \
    --mount "type=bind,src=$stack,dst=/course,readonly" \
    --mount "type=bind,src=$here/final_navigation.launch.py,dst=/final_navigation.launch.py,readonly" \
    --entrypoint /bin/bash sha256:ba683c62c16e853ba6bd3fce0d8a1d0bbda43ef8a0ee53dab5e98bc6bef1a4fa \
    -ec 'source /opt/ros/jazzy/setup.bash; source /opt/limo_ws/install/local_setup.bash
         source /course/install/local_setup.bash; exec ros2 launch /final_navigation.launch.py "$@"' final "${args[@]}"
