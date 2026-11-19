#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_ROOT="$(cd "${ROOT_DIR}/../.." && pwd)"

# Use a fresh directory after migration; retain old CMake caches for inspection.
BUILD_DIR_NAME="${BUILD_DIR_NAME:-build_ubuntu2004}"
BUILD_JOBS="${BUILD_JOBS:-2}"
[[ "$BUILD_JOBS" =~ ^[1-9][0-9]*$ ]] || { echo "BUILD_JOBS must be positive" >&2; exit 2; }
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  echo "Usage: bash $0 [CMake target ...]"
  echo "Default targets: rgbd_tum stereo_kitti test_kitti_settings"
  echo "Environment: BUILD_JOBS=2 BUILD_DIR_NAME=build_ubuntu2004 Pangolin_DIR OpenCV_DIR"
  exit 0
fi
if [[ -z "${Pangolin_DIR:-}" ]]; then
  for prefix in pangolin-dynaslam-ubuntu2004 pangolin-ubuntu2004; do
    candidate="${PROJECT_ROOT}/.deps/${prefix}/lib/cmake/Pangolin"
    if [[ -f "${candidate}/PangolinConfig.cmake" ]]; then
      export Pangolin_DIR="$candidate"
      break
    fi
  done
fi
PANGO_ARGS=()
if [[ -n "${Pangolin_DIR:-}" ]]; then PANGO_ARGS+=("-DPangolin_DIR=${Pangolin_DIR}"); fi
OPENCV_ARGS=()
if [[ -n "${OpenCV_DIR:-}" ]]; then OPENCV_ARGS+=("-DOpenCV_DIR=${OpenCV_DIR}"); fi

build_cmake_project() {
  local src_dir="$1"
  local build_dir="$2"
  local name="$3"
  shift 3

  echo "Configuring and building ${name} ..."
  cmake -S "${src_dir}" -B "${build_dir}" -DCMAKE_BUILD_TYPE=Release "$@"
  cmake --build "${build_dir}" -j "${BUILD_JOBS}"
}

build_cmake_project "${ROOT_DIR}/Thirdparty/DBoW2" "${ROOT_DIR}/Thirdparty/DBoW2/${BUILD_DIR_NAME}" "Thirdparty/DBoW2" "${OPENCV_ARGS[@]}"
# g2o is built by ORB_SLAM3's add_subdirectory; Sophus is used as headers.

echo "Uncompress vocabulary ..."
if [ ! -f "${ROOT_DIR}/Vocabulary/ORBvoc.txt" ]; then
  tar -xf "${ROOT_DIR}/Vocabulary/ORBvoc.txt.tar.gz" -C "${ROOT_DIR}/Vocabulary"
fi

cmake -S "${ROOT_DIR}" -B "${ROOT_DIR}/${BUILD_DIR_NAME}" -DCMAKE_BUILD_TYPE=Release \
  -DORB_SLAM3_BUILD_TESTS=ON "${OPENCV_ARGS[@]}" "${PANGO_ARGS[@]}"
if (($#)); then
  TARGETS=("$@")
else
  TARGETS=(mono_tum_headless rgbd_tum_headless rgbd_tum stereo_kitti test_kitti_settings)
fi
cmake --build "${ROOT_DIR}/${BUILD_DIR_NAME}" --target "${TARGETS[@]}" --parallel "${BUILD_JOBS}"
if [[ -x "${ROOT_DIR}/${BUILD_DIR_NAME}/test_kitti_settings" ]]; then
  (cd "${ROOT_DIR}/${BUILD_DIR_NAME}" && ctest --output-on-failure)
fi
