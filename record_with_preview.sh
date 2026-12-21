#!/usr/bin/env bash
set -u

if (( $# < 2 || $# > 3 )) || [[ ! $1 =~ ^/dev/video[0-9]+$ || ! $2 =~ ^(left|right|head)$ || ! ${3:-60} =~ ^[1-9][0-9]*$ ]]; then
    printf 'Usage: %s /dev/videoN left|right|head [seconds]\n' "${0##*/}" >&2
    exit 2
fi

device=$1
role=$2
duration=${3:-60}
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd) || exit 1
toolkit_dir=$script_dir/../camera_sdk/src/Trinet-tools

for program in ffmpeg ffplay ffprobe v4l2-ctl; do
    if ! command -v "$program" >/dev/null; then
        printf 'Required command is missing: %s\n' "$program" >&2
        exit 1
    fi
done

if ! size=$("$toolkit_dir/.venv/bin/python" - "$toolkit_dir" "$device" <<'PY'
import sys

sys.path.insert(0, sys.argv[1])
from scripts.record_uvc import advertised_h264_size

size = advertised_h264_size(sys.argv[2])
if size is None:
    sys.exit(f"No H.264 capture mode found on {sys.argv[2]}.")
print(f"{size[0]}x{size[1]}")
PY
); then
    exit 1
fi

output_dir=$script_dir/captures/$role
mkdir -p -- "$output_dir" || exit 1
take_dir=$(mktemp -d "$output_dir/preview_take_$(date +%Y%m%d_%H%M%S)_XXXXXX") || exit 1
cd -- "$take_dir" || exit 1

printf 'Recording %s from %s at %s for %s seconds. Start moving the board when the preview appears.\n' "$role" "$device" "$size" "$duration"
printf 'Saving to %s/video.mp4\n' "$take_dir"

# Only FFmpeg opens the camera. The player reads the stream from a pipe.
# Allow the preview to drop packets or close while the MP4 keeps recording.
ffmpeg -hide_banner -loglevel warning -stats -nostdin -f v4l2 -input_format h264 \
    -video_size "$size" -framerate 30 -i "$device" -t "$duration" -map 0:v:0 \
    -c:v copy -f tee \
    '[f=mp4]video.mp4|[f=mpegts:onfail=ignore:use_fifo=1:fifo_options=drop_pkts_on_overflow=1]pipe:1' |
    ffplay -hide_banner -loglevel warning -autoexit -an -f mpegts -x 720 \
        -window_title "Recording $role (${device##*/})" pipe:0
record_status=${PIPESTATUS[0]}

if ! ffprobe -v error -select_streams v:0 -show_entries stream=nb_frames \
    -of csv=p=0 video.mp4 | awk '/^[1-9][0-9]*$/ { found = 1 } END { exit !found }'; then
    printf 'No playable recording was saved at %s/video.mp4\n' "$take_dir" >&2
    exit 1
fi

if (( record_status != 0 )); then
    printf 'Recording ended early. Playable footage was saved at %s/video.mp4\n' "$take_dir" >&2
    exit "$record_status"
fi
printf '[ok] %s/video.mp4\n' "$take_dir"
