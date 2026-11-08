#!/usr/bin/env bash
# Build the original TF1 Mask R-CNN runtime and full DynaSLAM locally.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
    echo "Usage: bash $0 [--check-only]"
    echo "Environment: JOBS=4, DYNA_PYTHON_PREFIX, Pangolin_DIR, OpenCV_DIR"
    exit 0
fi
CHECK_ONLY=0
case "${1:-}" in '') ;; --check-only) CHECK_ONLY=1 ;; *) echo "Unknown option: $1" >&2; exit 2 ;; esac
JOBS="${JOBS:-4}"
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || { echo "JOBS must be positive" >&2; exit 2; }
PREFIX="${DYNA_PYTHON_PREFIX:-${PROJECT_ROOT}/.deps/dynaslam-python37}"
PYTHON="${PREFIX}/bin/python3.7"
DOWNLOADS="${PROJECT_ROOT}/.deps/downloads"

download() {
    local url="$1" file="$2" digest="$3"
    if [[ ! -f "$file" ]] || ! echo "$digest  $file" | sha256sum --check --status; then
        curl --fail --location --retry 2 "$url" -o "${file}.part"
        echo "$digest  ${file}.part" | sha256sum --check
        mv "${file}.part" "$file"
    fi
}

if (( ! CHECK_ONLY )); then
    for tool in curl cmake make cc c++ pkg-config tar; do command -v "$tool" >/dev/null; done
    MISSING=()
    for package in libssl-dev zlib1g-dev libbz2-dev liblzma-dev libffi-dev libboost-thread-dev; do
        [[ "$(dpkg-query -W -f='${db:Status-Status}' "$package" 2>/dev/null || true)" == installed ]] || MISSING+=("$package")
    done
    if ((${#MISSING[@]})); then
        echo "Install prerequisites: sudo apt-get install ${MISSING[*]}" >&2
        exit 2
    fi
    mkdir -p "$DOWNLOADS"
    if [[ ! -x "$PYTHON" ]]; then
        download https://www.python.org/ftp/python/3.7.17/Python-3.7.17.tgz \
            "${DOWNLOADS}/Python-3.7.17.tgz" fd50161bc2a04f4c22a0971ff0f3856d98b4bf294f89740a9f06b520aae63b49
        mkdir -p "${PROJECT_ROOT}/.deps/python37-source"
        tar -xzf "${DOWNLOADS}/Python-3.7.17.tgz" -C "${PROJECT_ROOT}/.deps/python37-source"
        (
            cd "${PROJECT_ROOT}/.deps/python37-source/Python-3.7.17"
            ./configure --prefix="$PREFIX" --enable-shared --with-ensurepip=install \
                LDFLAGS="-Wl,-rpath,${PREFIX}/lib"
            make -j"$JOBS"
            make install
        )
    fi
    "$PYTHON" -m pip install 'pip==23.3.2' 'setuptools==67.8.0' 'wheel==0.42.0'
    "$PYTHON" -m pip install 'numpy==1.18.5' 'Cython==0.29.36'
    "$PYTHON" -m pip install --no-build-isolation -r "${SCRIPT_DIR}/dynaslam_requirements.txt"
    download https://github.com/matterport/Mask_RCNN/releases/download/v2.0/mask_rcnn_coco.h5 \
        "${DOWNLOADS}/mask_rcnn_coco.h5" ab8f779d74d790abe4fcf3f60ab368129df5ee866262c439c6bae5af13afaf56
    cp "${DOWNLOADS}/mask_rcnn_coco.h5" "${PROJECT_ROOT}/src/DynaSLAM/src/python/mask_rcnn_coco.h5"
    if [[ ! -s "${PROJECT_ROOT}/src/DynaSLAM/Vocabulary/ORBvoc.txt" ]]; then
        tar -xzf "${PROJECT_ROOT}/src/DynaSLAM/Vocabulary/ORBvoc.txt.tar.gz" \
            -C "${PROJECT_ROOT}/src/DynaSLAM/Vocabulary"
    fi
fi

"$PYTHON" - <<'PY'
import sys, ssl, bz2, lzma, ctypes
import tensorflow as tf
import keras
import numpy
import scipy
import h5py
import skimage
import pycocotools.mask
assert sys.version_info[:2] == (3, 7)
assert tf.__version__ == '1.15.5' and keras.__version__ == '2.2.4'
print('DynaSLAM runtime:', sys.version.split()[0], 'TensorFlow', tf.__version__, 'Keras', keras.__version__)
PY
echo "ab8f779d74d790abe4fcf3f60ab368129df5ee866262c439c6bae5af13afaf56  ${PROJECT_ROOT}/src/DynaSLAM/src/python/mask_rcnn_coco.h5" | sha256sum --check
[[ -s "${PROJECT_ROOT}/src/DynaSLAM/Vocabulary/ORBvoc.txt" ]] || { echo "Missing DynaSLAM ORB vocabulary" >&2; exit 2; }
if (( CHECK_ONLY )); then exit 0; fi

PANGO_CONFIG="${Pangolin_DIR:-${PROJECT_ROOT}/.deps/pangolin-dynaslam-ubuntu2004/lib/cmake/Pangolin}"
if [[ ! -f "${PANGO_CONFIG}/PangolinConfig.cmake" ]]; then
    PANGO_SOURCE="${PROJECT_ROOT}/.deps/Pangolin"
    [[ -f "${PANGO_SOURCE}/CMakeLists.txt" ]] || { echo "Restore .deps/Pangolin source first" >&2; exit 2; }
    cmake -S "$PANGO_SOURCE" -B "${PANGO_SOURCE}/build_dynaslam_ubuntu2004" \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="${PROJECT_ROOT}/.deps/pangolin-dynaslam-ubuntu2004" \
        -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF \
        -DBUILD_PANGOLIN_PYTHON=OFF -DBUILD_PANGOLIN_VIDEO=OFF
    cmake --build "${PANGO_SOURCE}/build_dynaslam_ubuntu2004" --parallel "$JOBS"
    cmake --install "${PANGO_SOURCE}/build_dynaslam_ubuntu2004"
fi
DYNA="${PROJECT_ROOT}/src/DynaSLAM"
OPENCV="${OpenCV_DIR:-/usr/lib/x86_64-linux-gnu/cmake/opencv4}"
cmake -S "${DYNA}/Thirdparty/DBoW2" -B "${DYNA}/Thirdparty/DBoW2/build_full_ubuntu2004" \
    -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR="$OPENCV"
cmake --build "${DYNA}/Thirdparty/DBoW2/build_full_ubuntu2004" --parallel "$JOBS"
cmake -S "${DYNA}/Thirdparty/g2o" -B "${DYNA}/Thirdparty/g2o/build_full_ubuntu2004" -DCMAKE_BUILD_TYPE=Release
cmake --build "${DYNA}/Thirdparty/g2o/build_full_ubuntu2004" --parallel "$JOBS"
cmake -S "$DYNA" -B "${DYNA}/build_full_ubuntu2004" -DCMAKE_BUILD_TYPE=Release \
    -DOpenCV_DIR="$OPENCV" -DPangolin_DIR="$PANGO_CONFIG" \
    -DDYNA_SLAM_WITH_MASKRCNN=ON -DDYNA_SLAM_BUILD_TESTS=ON \
    -DPython3_EXECUTABLE="$PYTHON" -DPython3_ROOT_DIR="$PREFIX"
cmake --build "${DYNA}/build_full_ubuntu2004" --parallel "$JOBS"
(cd "${DYNA}/build_full_ubuntu2004" && ctest --output-on-failure)
echo "Full DynaSLAM built. Run scripts/run_dynaslam_full.sh --help for commands."
