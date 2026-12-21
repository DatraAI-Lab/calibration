#!/usr/bin/env bash
set -euo pipefail

if (( $# != 3 )) || [[ $1 == --help || $1 == -h ]]; then
    printf 'Usage: %s VIDEO TAG_EDGE_MM mono|left-eye|right-eye > intrinsics.json\n' "${0##*/}"
    printf 'Select an eye only for a side-by-side stereo recording. Use mono for a separate eye file.\n'
    if [[ ${1:-} == --help || ${1:-} == -h ]]; then
        exit 0
    fi
    exit 2
fi

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
build_dir=$(mktemp -d)
trap 'rm -rf -- "$build_dir"' EXIT
read -r -a opencv_flags <<< "$(pkg-config --cflags opencv5)"
g++ -std=c++17 -O2 "${opencv_flags[@]}" "$script_dir/calibrate_intrinsics.cpp" \
    -o "$build_dir/calibrate_intrinsics" -lopencv_calib -lopencv_geometry \
    -lopencv_objdetect -lopencv_videoio -lopencv_imgproc -lopencv_core
"$build_dir/calibrate_intrinsics" "$@"
