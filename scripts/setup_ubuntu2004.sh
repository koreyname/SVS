#!/usr/bin/env bash
# System dependencies, then the existing Pangolin in a new local prefix.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
INSTALL_APT=0
case "${1:-}" in
    --install-apt) INSTALL_APT=1 ;;
    --help|-h) echo "Usage: bash $0 [--install-apt] (run as normal user; sudo only for apt)"; exit 0 ;;
    '') ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
esac
source /etc/os-release
if [[ "${ID}" != ubuntu || "${VERSION_ID}" != 20.04 ]]; then
    echo "Expected Ubuntu 20.04; found ${PRETTY_NAME}. No changes made." >&2; exit 2
fi
if [[ $EUID == 0 ]]; then
    echo "Run as your normal user. --install-apt invokes sudo only for apt." >&2; exit 2
fi
PACKAGES=(build-essential cmake pkg-config libopencv-dev libeigen3-dev libglew-dev
    libgl1-mesa-dev libx11-dev libjpeg-dev libpng-dev python3-numpy python3-opencv python3-yaml)
MISSING=()
for package in "${PACKAGES[@]}"; do
    [[ "$(dpkg-query -W -f='${db:Status-Status}' "$package" 2>/dev/null || true)" == installed ]] || MISSING+=("$package")
done
if ((${#MISSING[@]})); then
    echo "Missing packages: ${MISSING[*]}"
    echo "System changes required: sudo apt-get update; sudo apt-get install --no-install-recommends ${MISSING[*]}"
    if (( ! INSTALL_APT )); then
        echo "Re-run with --install-apt, or install these packages in a terminal first." >&2; exit 2
    fi
    sudo apt-get update
    sudo apt-get install --no-install-recommends "${MISSING[@]}"
fi
MANIFEST_DIR="${PROJECT_ROOT}/.deps/manifests"
mkdir -p "$MANIFEST_DIR"
dpkg-query -W -f='${Package}\t${Version}\n' "${PACKAGES[@]}" > "${MANIFEST_DIR}/ubuntu2004-packages-$(date +%Y%m%d_%H%M%S).tsv"
PANGO_SOURCE="${PROJECT_ROOT}/.deps/Pangolin"
PANGO_PREFIX="${PROJECT_ROOT}/.deps/pangolin-ubuntu2004"
if [[ ! -f "${PANGO_SOURCE}/CMakeLists.txt" ]]; then
    echo "Missing existing Pangolin source: ${PANGO_SOURCE}. Restore it; no sources will be replaced." >&2; exit 2
fi
JOBS="${JOBS:-4}"
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || { echo "JOBS must be a positive integer" >&2; exit 2; }
echo "Building existing Pangolin into ${PANGO_PREFIX}; old .deps/pangolin is retained."
git -C "$PANGO_SOURCE" rev-parse HEAD > "${MANIFEST_DIR}/pangolin-source-commit.txt"
git -C "$PANGO_SOURCE" diff --binary HEAD > "${MANIFEST_DIR}/pangolin-existing-source.patch"
cmake -S "$PANGO_SOURCE" -B "${PANGO_SOURCE}/build_ubuntu2004" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PANGO_PREFIX" \
    -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF \
    -DBUILD_PANGOLIN_PYTHON=OFF -DBUILD_PANGOLIN_VIDEO=OFF
cmake --build "${PANGO_SOURCE}/build_ubuntu2004" --parallel "$JOBS"
cmake --install "${PANGO_SOURCE}/build_ubuntu2004"
echo "Dependencies ready. Next: bash ${PROJECT_ROOT}/src/ORBSLAM2/build.sh"
