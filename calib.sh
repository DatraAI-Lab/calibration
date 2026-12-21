#!/usr/bin/env bash
# Preview connected Trinets in separate ffplay windows without recording.
set -u

if [[ ${1:-} == -h || ${1:-} == --help ]]; then
    printf 'Usage: bash %s [/dev/video2 /dev/video4 ...]\n' "${0##*/}"
    printf 'Omit device paths to discover Trinet cameras automatically.\n'
    exit 0
fi

if ! command -v ffplay >/dev/null; then
    printf 'ffplay is required. On Arch Linux it is provided by ffmpeg.\n' >&2
    exit 1
fi

devices=("$@")
if (( ${#devices[@]} == 0 )); then
    script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd) || exit 1
    root=$script_dir/../camera_sdk/src/Trinet-tools
    if [[ ! -f $root/scripts/record_uvc.py ]]; then
        printf 'Trinet-tools was not found at %s. You can also pass /dev/video devices explicitly.\n' "$root" >&2
        exit 1
    fi
    if [[ ! -x $root/.venv/bin/python ]]; then
        printf 'Trinet-tools Python environment is missing at %s/.venv. You can also pass /dev/video devices explicitly.\n' "$root" >&2
        exit 1
    fi
    if ! reported=$(cd -- "$root" && .venv/bin/python scripts/record_uvc.py --list); then
        printf '%s\n' "${reported:-Trinet device discovery failed.}" >&2
        exit 1
    fi
    while read -r node _; do
        if [[ $node =~ ^/dev/video[0-9]+$ ]]; then
            devices+=("$node")
        fi
    done <<< "$reported"
fi

if (( ${#devices[@]} == 0 )); then
    printf 'No Trinet cameras found in USB webcam mode.\n' >&2
    exit 1
fi

declare -A seen=()
unique_devices=()
for device in "${devices[@]}"; do
    if [[ ! $device =~ ^/dev/video[0-9]+$ ]]; then
        printf 'Expected a device like /dev/video2, got %s\n' "$device" >&2
        exit 2
    fi
    if [[ ! ${seen[$device]+listed} ]]; then
        seen[$device]=1
        unique_devices+=("$device")
    fi
done

pids=()
close_previews() {
    trap '' INT TERM
    local -a running
    mapfile -t running < <(jobs -pr)
    if (( ${#running[@]} )); then
        kill -TERM "${running[@]}" 2>/dev/null || true
        sleep 1
        mapfile -t running < <(jobs -pr)
        if (( ${#running[@]} )); then
            kill -KILL "${running[@]}" 2>/dev/null || true
        fi
    fi
    wait 2>/dev/null || true
}
trap 'close_previews; exit 130' INT
trap 'close_previews; exit 143' TERM

for device in "${unique_devices[@]}"; do
    formats=$(v4l2-ctl -d "$device" --list-formats-ext 2>/dev/null) || formats=
    size=$(awk '
        /\[[0-9]+\]:/ { h264 = /\047H264\047/ }
        h264 && /Size: Discrete/ {
            split($3, dimensions, "x")
            pixels = dimensions[1] * dimensions[2]
            if (pixels > largest) {
                largest = pixels
                size = $3
            }
        }
        END { print size }
    ' <<< "$formats")
    size=${size:-1920x1080}
    printf 'Opening live preview for %s at %s\n' "$device" "$size"
    options=(
        -hide_banner -loglevel warning -nostats -autoexit
        -window_title "Trinet live - ${device##*/}" -x 560 -an
        -f video4linux2 -input_format h264 -video_size "$size" -framerate 30
    )
    ffplay "${options[@]}" "$device" &
    pids+=("$!")
done

status=0
for index in "${!pids[@]}"; do
    if ! wait "${pids[index]}"; then
        printf 'Live preview failed for %s\n' "${unique_devices[index]}" >&2
        status=1
    fi
done
exit "$status"
