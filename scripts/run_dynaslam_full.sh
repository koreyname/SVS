#!/usr/bin/env bash
# Run full DynaSLAM; Viewer choice is independent of the algorithm stages.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
usage() {
    echo "Usage: bash $0 rgbd|kitti --camera-yaml FILE --dataset DIR [options]"
    echo "RGB-D: auto-detect association files, or pair rgb.txt/depth.txt; --associations FILE overrides."
    echo "Options: --output-root DIR --masks DIR|no_save --viewer --save-images (RGB-D only)"
    echo "         --vocabulary FILE --args-yaml FILE"
    echo "Each run creates a timestamped child under --output-root (default: result/single_runs)."
    echo "Masks are saved by default to <run>/masks; --masks DIR selects/reuses a cache, no_save disables saving."
    echo "--save-images additionally saves RGB-D inpainted images and final masks."
    echo "--output-dir is a compatibility alias for --output-root."
}
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then usage; exit 0; fi
MODE="${1:-}"
[[ "$MODE" == rgbd || "$MODE" == kitti ]] || { usage >&2; exit 2; }
shift
CAMERA="" DATASET="" ASSOCIATIONS="" OUTPUT_ROOT="" MASKS="" VIEWER=0 SAVE_IMAGES=0
VOCABULARY="${PROJECT_ROOT}/src/DynaSLAM/Vocabulary/ORBvoc.txt"
ARGS="${PROJECT_ROOT}/args.yaml"
while (($#)); do
    case "$1" in
        --viewer) VIEWER=1; shift ;;
        --save-images) SAVE_IMAGES=1; shift ;;
        --camera-yaml|--dataset|--associations|--output-root|--output-dir|--masks|--vocabulary|--args-yaml)
            (($# >= 2)) || { echo "Missing value for $1" >&2; exit 2; }
            case "$1" in
                --camera-yaml) CAMERA="$2" ;; --dataset) DATASET="$2" ;;
                --associations) ASSOCIATIONS="$2" ;; --output-root|--output-dir) OUTPUT_ROOT="$2" ;;
                --masks) MASKS="$2" ;; --vocabulary) VOCABULARY="$2" ;; --args-yaml) ARGS="$2" ;;
            esac
            shift 2 ;;
        *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
done
[[ -f "$CAMERA" && -d "$DATASET" && -f "$VOCABULARY" && -f "$ARGS" ]] || {
    echo "Camera, dataset, vocabulary and args paths must exist." >&2; exit 2;
}
CAMERA="$(realpath "$CAMERA")" DATASET="$(realpath "$DATASET")"
VOCABULARY="$(realpath "$VOCABULARY")" ARGS="$(realpath "$ARGS")"
if [[ "$MODE" == rgbd ]]; then
    if [[ -n "$ASSOCIATIONS" ]]; then
        [[ -f "$ASSOCIATIONS" ]] || { echo "--associations file not found: $ASSOCIATIONS" >&2; exit 2; }
        ASSOCIATIONS="$(realpath "$ASSOCIATIONS")"
    fi
    EXECUTABLE="${PROJECT_ROOT}/src/DynaSLAM/Examples/RGB-D/rgbd_tum"
else
    (( ! SAVE_IMAGES )) || { echo "--save-images is RGB-D only" >&2; exit 2; }
    EXECUTABLE="${PROJECT_ROOT}/src/DynaSLAM/Examples/Stereo/stereo_kitti"
fi
if (( ! VIEWER )); then EXECUTABLE+="_headless"; fi
[[ -x "$EXECUTABLE" ]] || { echo "Build first: bash scripts/setup_dynaslam_full.sh" >&2; exit 2; }
OUTPUT_ROOT="$(realpath -m "${OUTPUT_ROOT:-${PROJECT_ROOT}/result/single_runs}")"
DISPLAY_MODE=headless
if (( VIEWER )); then DISPLAY_MODE=viewer; fi
PYTHON_BIN="${PYTHON_BIN:-$(command -v python3)}"
OUTPUT="$("$PYTHON_BIN" "${SCRIPT_DIR}/lib/run_paths.py" --root "$OUTPUT_ROOT" \
    --algorithm DynaSLAM --input-mode "$MODE" --display-mode "$DISPLAY_MODE")"
if [[ "$MODE" == rgbd ]]; then
    INDEX_ARGS=(--dataset "$DATASET" --output "${OUTPUT}/associations.txt")
    if [[ -n "$ASSOCIATIONS" ]]; then INDEX_ARGS+=(--associations "$ASSOCIATIONS"); fi
    "$PYTHON_BIN" "${SCRIPT_DIR}/lib/prepare_rgbd.py" "${INDEX_ARGS[@]}"
    ASSOCIATIONS="${OUTPUT}/associations.txt"
fi
MASKS="${MASKS:-${OUTPUT}/masks}"
if [[ "$MASKS" != no_save ]]; then MASKS="$(realpath -m "$MASKS")"; fi
CMD=("$EXECUTABLE" "$VOCABULARY" "$CAMERA" "$DATASET")
if [[ "$MODE" == rgbd ]]; then CMD+=("$ASSOCIATIONS"); fi
CMD+=("$MASKS")
if (( SAVE_IMAGES )); then CMD+=("${OUTPUT}/inpaint"); fi
export DYNA_SLAM_FULL_MODE=1
export ORB_SLAM_ARGS="$ARGS"
export MPLBACKEND="${MPLBACKEND:-Agg}"
{
    printf '#!/usr/bin/env bash\nset -euo pipefail\n'
    printf 'cd %q\n' "$OUTPUT"
    printf 'export DYNA_SLAM_FULL_MODE=1\n'
    printf 'export ORB_SLAM_ARGS=%q\n' "$ARGS"
    printf 'export MPLBACKEND=%q\n' "$MPLBACKEND"
    for variable in DYNA_SLAM_MASK_WEIGHTS DYNA_SLAM_MASK_SETTINGS DYNA_SLAM_TF_THREADS; do
        if [[ -v "$variable" ]]; then printf 'export %s=%q\n' "$variable" "${!variable}"; fi
    done
    printf '%q ' "${CMD[@]}"
    printf '\n'
} > "${OUTPUT}/command.sh"
echo "Full DynaSLAM ($MODE); output: $OUTPUT"
cd "$OUTPUT"
"${CMD[@]}" 2>&1 | tee slam.log
