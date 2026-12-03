#!/usr/bin/env bash
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$root"

usage() {
    echo "Usage: $0 {build|scan [PORT]|live-view [PORT]|check|odom|view|odom-view|record [NAME]|play BAG}"
}

case ${1:-} in
    build|check|odom|view|odom-view) [[ $# == 1 ]] || { usage; exit 2; } ;;
    scan|live-view|record) [[ $# -le 2 ]] || { usage; exit 2; } ;;
    play) [[ $# == 2 ]] || { usage; exit 2; } ;;
    *) usage; exit 2 ;;
esac

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy is unavailable. Use ./docker.sh on the desktop or install Jazzy ROS Base." >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
export ROS_HOME="$root/.ros"

cd ros_ws
base_args=()
install_dir=install
if [[ ${LIDAR_DOCKER:-0} == 1 ]]; then
    install_dir=.docker/install
    base_args=(--log-base .docker/log)
    build_args=(--build-base .docker/build --install-base "$install_dir")
else
    build_args=()
fi

if [[ $1 == build ]]; then
    exec colcon "${base_args[@]}" build "${build_args[@]}" --executor sequential --packages-select rplidar_ros
fi

case $1 in
    scan|live-view)
        port=${2:-/dev/ttyUSB0}
        if [[ ! -c "$port" || ! -r "$port" || ! -w "$port" ]]; then
            echo "Serial port missing or inaccessible: $port" >&2
            exit 1
        fi
        if [[ ! -f "$install_dir/setup.bash" ]]; then
            echo "Build the driver first with the build command in this environment." >&2
            exit 1
        fi
        source "$install_dir/setup.bash"
        launch_file=rplidar_c1_launch.py
        if [[ $1 == live-view ]]; then
            launch_file=view_rplidar_c1_launch.py
        fi
        exec ros2 launch rplidar_ros "$launch_file" "serial_port:=$port"
        ;;
    check)
        exec ros2 topic hz /scan --window 30
        ;;
    odom)
        export OPENBLAS_NUM_THREADS=${LIDAR_BLAS_THREADS:-1}
        exec python3 "$root/tools/scan_odometry_node.py"
        ;;
    view)
        exec rviz2 -d "$root/ros_ws/src/rplidar_ros/rviz/rplidar_ros.rviz"
        ;;
    odom-view)
        exec rviz2 -d "$root/config/odometry.rviz"
        ;;
    record)
        name=${2:-c1-$(date +%Y%m%d-%H%M%S)}
        if [[ ! "$name" =~ ^[a-zA-Z0-9][a-zA-Z0-9._-]*$ ]]; then
            echo "Use a bag name containing letters, numbers, dots, underscores or hyphens." >&2
            exit 2
        fi
        mkdir -p "$root/bags"
        exec ros2 bag record -o "$root/bags/$name" --topics /scan
        ;;
    play)
        exec ros2 bag play "$root/$2"
        ;;
esac
