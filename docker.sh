#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
default_image=alin-uav-follow-sim:jazzy
if [[ ${1:-} == view || ${1:-} == odom-view || ${1:-} == live-view ]]; then
    default_image=rplidar-c1:jazzy
fi
image=${LIDAR_IMAGE:-$default_image}
if [[ $# == 0 ]]; then
    echo "Usage: $0 {build|scan [HOST_PORT]|live-view [HOST_PORT]|check|odom|view|odom-view|record [NAME]|play BAG}"
    exit 2
fi

args=(--rm -i --pull=never --network host --ipc host
      --user "$(id -u):$(id -g)" -e HOME=/tmp -e LIDAR_DOCKER=1 -e ROS_DOMAIN_ID
      --mount "type=bind,src=$root,dst=/workspace" --workdir /workspace
      --entrypoint bash)
if [[ -t 0 && -t 1 ]]; then
    args+=(-t)
fi

case $1 in
    scan|live-view)
        if [[ $# -gt 2 ]]; then
            echo "Usage: $0 $1 [HOST_PORT]" >&2
            exit 2
        fi
        port=${2:-/dev/ttyUSB0}
        device=$(readlink -f -- "$port") || device=""
        if [[ ! -c "$device" ]]; then
            echo "Serial device not found: $port" >&2
            exit 1
        fi
        args+=(--device "$device:/dev/lidar:rw" --group-add "$(stat -c %g -- "$device")")
        set -- "$1" /dev/lidar
        ;;
esac

case $1 in
    view|odom-view|live-view)
        auth=${XAUTHORITY:-$HOME/.Xauthority}
        if [[ -z ${DISPLAY:-} || ! -d /tmp/.X11-unix || ! -r "$auth" ]]; then
            echo "RViz requires a desktop terminal with DISPLAY, an X11 socket and a readable Xauthority file." >&2
            exit 1
        fi
        args+=(-e DISPLAY -e XAUTHORITY=/tmp/lidar.xauth -e QT_X11_NO_MITSHM=1
               -e LIBGL_ALWAYS_SOFTWARE=1
               --mount type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix,readonly
               --mount "type=bind,src=$auth,dst=/tmp/lidar.xauth,readonly")
        ;;
esac

exec docker run "${args[@]}" "$image" /workspace/run.sh "$@"
