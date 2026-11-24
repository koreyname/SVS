#!/usr/bin/env bash
set -eo pipefail
ORB_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${ORB_ROOT}/../.." && pwd)"
source "${ROS_SETUP:-/opt/ros/noetic/setup.bash}"
set -u
JOBS="${BUILD_JOBS:-${JOBS:-2}}"
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || { echo "BUILD_JOBS must be positive" >&2; exit 2; }
for library in Thirdparty/DBoW2/lib/libDBoW2.so Thirdparty/g2o/lib/libg2o.so; do
    [[ -s "${ORB_ROOT}/${library}" ]] || {
        echo "Missing ${library}; first run bash ${ORB_ROOT}/build.sh" >&2; exit 2;
    }
done
export ROS_PACKAGE_PATH="${ORB_ROOT}/Examples/ROS:${ROS_PACKAGE_PATH:-}"
OPENCV_CONFIG="${OpenCV_DIR:-/usr/lib/x86_64-linux-gnu/cmake/opencv4}"
PANGOLIN_CONFIG="${Pangolin_DIR:-${PROJECT_ROOT}/.deps/pangolin-ubuntu2004/lib/cmake/Pangolin}"
# Build the current core too; an old library can miss fixes used by ROS nodes.
cmake -S "$ORB_ROOT" -B "${ORB_ROOT}/build_ros_core" \
    -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR="$OPENCV_CONFIG" -DPangolin_DIR="$PANGOLIN_CONFIG"
cmake --build "${ORB_ROOT}/build_ros_core" --target ORB_SLAM2 --parallel "$JOBS"
cmake -S "${ORB_ROOT}/Examples/ROS/ORB_SLAM2" \
    -B "${ORB_ROOT}/Examples/ROS/ORB_SLAM2/build_noetic" \
    -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 \
    -DOpenCV_DIR="$OPENCV_CONFIG" -DPangolin_DIR="$PANGOLIN_CONFIG" "$@"
cmake --build "${ORB_ROOT}/Examples/ROS/ORB_SLAM2/build_noetic" --parallel "$JOBS"
