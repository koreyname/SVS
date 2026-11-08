#!/bin/bash
set -euo pipefail
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
PROJECT_ROOT="$(cd "${HERE}/.." && pwd)"
if [[ -z "${PYTHON_BIN:-}" && -x "${PROJECT_ROOT}/.venv-eval/bin/python" ]]; then
    PYTHON_BIN="${PROJECT_ROOT}/.venv-eval/bin/python"
fi
PYTHON_BIN="${PYTHON_BIN:-${PROJECT_ROOT}/.venv/bin/python}"
if [[ ! -x "$PYTHON_BIN" ]]; then PYTHON_BIN="$(command -v python3)"; fi
exec "${PYTHON_BIN}" -u "${HERE}/lib/batch_experiments.py" \
    --config "${HERE}/batch_experiments.yaml" "$@"
