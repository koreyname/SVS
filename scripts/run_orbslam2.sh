#!/usr/bin/env bash
# ORB-SLAM2 单次运行：rgbd / kitti 共用参数、日志和防御配置。
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
PYTHON_BIN="${PYTHON_BIN:-${PROJECT_ROOT}/.venv/bin/python}"
if [[ ! -x "$PYTHON_BIN" ]]; then PYTHON_BIN="$(command -v python3)"; fi
case "${1:-}" in
    rgbd|kitti) INPUT_MODE="$1"; shift ;;
    --help|-h|'')
        echo "Usage: bash $0 rgbd|kitti [options]"
        exec "$PYTHON_BIN" "${SCRIPT_DIR}/lib/slam_runner.py" --algorithm ORBSLAM2 --help ;;
    *) echo "Usage: bash $0 rgbd|kitti [options]" >&2; exit 2 ;;
esac
exec "$PYTHON_BIN" -u "${SCRIPT_DIR}/lib/slam_runner.py" \
    --algorithm ORBSLAM2 --input-mode "$INPUT_MODE" "$@"
