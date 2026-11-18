#!/usr/bin/env bash
# Original build order with fresh caches and retained previous outputs.
set -euo pipefail
ORB_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${ORB_ROOT}/../.." && pwd)"
JOBS="${JOBS:-4}"
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || { echo "JOBS must be a positive integer" >&2; exit 2; }
for tool in cmake make gcc g++; do
    command -v "$tool" >/dev/null || { echo "Missing $tool. Run scripts/setup_ubuntu2004.sh first." >&2; exit 2; }
done
OpenCV_DIR="${OpenCV_DIR:-/usr/lib/x86_64-linux-gnu/cmake/opencv4}"
Pangolin_DIR="${Pangolin_DIR:-${PROJECT_ROOT}/.deps/pangolin-ubuntu2004/lib/cmake/Pangolin}"
for config in "$OpenCV_DIR/OpenCVConfig.cmake" "$Pangolin_DIR/PangolinConfig.cmake"; do
    [[ -f "$config" ]] || { echo "Missing $config. Run scripts/setup_ubuntu2004.sh first." >&2; exit 2; }
done
BACKUP="${PROJECT_ROOT}/result/migration_build_$(date +%Y%m%d_%H%M%S)_$$/previous"
mkdir -p "$BACKUP"
for folder in lib Thirdparty/DBoW2/lib Thirdparty/g2o/lib; do
    if [[ -d "${ORB_ROOT}/$folder" ]]; then mkdir -p "${BACKUP}/$(dirname "$folder")"; cp -a "${ORB_ROOT}/$folder" "${BACKUP}/$folder"; fi
done
for binary in Examples/Stereo/stereo_kitti Examples/Stereo/stereo_kitti_headless Examples/Stereo/stereo_euroc Examples/RGB-D/rgbd_tum Examples/RGB-D/rgbd_tum_headless Examples/Monocular/mono_tum Examples/Monocular/mono_tum_headless Examples/Monocular/mono_kitti Examples/Monocular/mono_kitti_headless Examples/Monocular/mono_euroc; do
    if [[ -f "${ORB_ROOT}/$binary" ]]; then mkdir -p "${BACKUP}/$(dirname "$binary")"; cp -a "${ORB_ROOT}/$binary" "${BACKUP}/$binary"; fi
done
echo "Previous outputs retained in $BACKUP"
cmake -S "${ORB_ROOT}/Thirdparty/DBoW2" -B "${ORB_ROOT}/Thirdparty/DBoW2/build_ubuntu2004" -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR="$OpenCV_DIR"
cmake --build "${ORB_ROOT}/Thirdparty/DBoW2/build_ubuntu2004" --parallel "$JOBS"
cmake -S "${ORB_ROOT}/Thirdparty/g2o" -B "${ORB_ROOT}/Thirdparty/g2o/build_ubuntu2004" -DCMAKE_BUILD_TYPE=Release
cmake --build "${ORB_ROOT}/Thirdparty/g2o/build_ubuntu2004" --parallel "$JOBS"
if [[ ! -s "${ORB_ROOT}/Vocabulary/ORBvoc.txt" ]]; then
    tar -xf "${ORB_ROOT}/Vocabulary/ORBvoc.txt.tar.gz" -C "${ORB_ROOT}/Vocabulary"
fi
cmake -S "$ORB_ROOT" -B "${ORB_ROOT}/build_ubuntu2004" -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR="$OpenCV_DIR" -DPangolin_DIR="$Pangolin_DIR" "$@"
cmake --build "${ORB_ROOT}/build_ubuntu2004" --parallel "$JOBS"
