#!/usr/bin/env python3
import argparse
import json
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
import time


ROOT = Path(__file__).resolve().parent
TOOLKIT = ROOT.parent / "camera_sdk" / "src" / "Trinet-tools"
CAMERAS = {
    "left": ("4dd8911a60f524d7988b6b0f82852717", "preview_take_20261219_152959_3fTZ1j"),
    "right": ("6b6c4e3f6e2b4ff97378ce04dbc5f10e", "preview_take_20261219_153554_IuhqEG"),
    "head": ("0bd82c36ddfa710ad76c83a55b8916a7", "preview_take_20261219_154128_smHHSA"),
}


def connected_cameras():
    script = """
import json
from scripts.record_uvc import advertised_h264_size, find_trinet_nodes

print(json.dumps([
    (node, serial, advertised_h264_size(node))
    for node, serial in find_trinet_nodes()
]))
"""
    result = subprocess.check_output(
        [str(TOOLKIT / ".venv/bin/python"), "-c", script], cwd=TOOLKIT, text=True
    )
    return {serial: (node, size) for node, serial, size in json.loads(result)}


def compile_corrector(output):
    flags = subprocess.check_output(["pkg-config", "--cflags", "opencv5"], text=True)
    subprocess.run(
        ["g++", "-std=c++17", "-O2", *shlex.split(flags),
         str(ROOT / "corrected_preview.cpp"), "-o", str(output),
         "-lopencv_geometry", "-lopencv_imgproc", "-lopencv_core"],
        check=True,
    )


def start_preview(role, node, calibration, corrector, processes):
    captures = [
        "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error",
        "-f", "v4l2", "-input_format", "h264", "-video_size", "1920x1080",
        "-framerate", "30", "-threads", "2", "-i", node,
        "-an", "-filter_threads", "1", "-vf", "scale=640:360",
        "-pix_fmt", "bgr24", "-threads:v", "1", "-f", "rawvideo", "pipe:1",
    ]
    player = [
        "ffplay", "-hide_banner", "-loglevel", "error", "-autoexit",
        "-window_title", f"{role.title()} | corrected", "-an",
        "-f", "rawvideo", "-pixel_format", "bgr24", "-video_size", "640x360",
        "-framerate", "30", "pipe:0",
    ]
    capture = subprocess.Popen(captures, stdout=subprocess.PIPE, start_new_session=True)
    processes.append(capture)
    with capture.stdout:
        remap = subprocess.Popen(
            [str(corrector), str(calibration)], stdin=capture.stdout,
            stdout=subprocess.PIPE, start_new_session=True,
        )
    processes.append(remap)
    with remap.stdout:
        window = subprocess.Popen(player, stdin=remap.stdout, start_new_session=True)
    processes.append(window)
    print(f"Opening {role} corrected preview from {node}", flush=True)
    return capture, remap, window


def stop_processes(processes):
    running = [process for process in processes if process.poll() is None]
    for process in reversed(running):
        process.terminate()
    deadline = time.monotonic() + 1
    for process in running:
        try:
            process.wait(timeout=max(0, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def main():
    parser = argparse.ArgumentParser(description="Open live undistorted TriNet camera previews.")
    parser.add_argument("role", nargs="?", choices=CAMERAS, help="Open only this camera")
    args = parser.parse_args()
    processes = []
    try:
        for program in ("ffmpeg", "ffplay", "g++", "pkg-config"):
            if shutil.which(program) is None:
                raise RuntimeError(f"Required command missing: {program}")
        connected = connected_cameras()
        selected = {}
        for role in (args.role,) if args.role else CAMERAS:
            serial, take = CAMERAS[role]
            if serial not in connected:
                print(f"{role.title()} camera is not connected in USB webcam mode.", file=sys.stderr)
                continue
            node, size = connected[serial]
            if size != [1920, 1080]:
                raise RuntimeError(f"{role.title()} on {node} does not advertise calibrated 1920x1080 H.264.")
            selected[role] = (node, ROOT / "captures" / role / take / "intrinsics.json")
        if not selected:
            return 1
        with tempfile.TemporaryDirectory(prefix="trinet-corrected-") as directory:
            corrector = Path(directory) / "correct"
            compile_corrector(corrector)
            windows = {
                role: start_preview(role, node, calibration, corrector, processes)
                for role, (node, calibration) in selected.items()
            }
            failed = False
            while windows:
                for role, pipeline in list(windows.items()):
                    capture, remap, window = pipeline
                    statuses = [process.poll() for process in pipeline]
                    if statuses[2] is None and all(status in (None, 0) for status in statuses[:2]):
                        continue
                    if any(status not in (None, 0, -13) for status in statuses):
                        print(f"{role.title()} preview stopped with an error.", file=sys.stderr)
                        failed = True
                    stop_processes(pipeline)
                    del windows[role]
                time.sleep(0.1)
            return int(failed)
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, subprocess.SubprocessError) as error:
        print(f"Corrected preview: {error}", file=sys.stderr)
        return 1
    finally:
        stop_processes(processes)


if __name__ == "__main__":
    sys.exit(main())
