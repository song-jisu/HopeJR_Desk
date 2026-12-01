"""Record RealSense RGB-D and Desk telemetry. Robot access is read-only."""
from __future__ import annotations

import argparse
import json
import threading
import time
import urllib.request
from pathlib import Path

import cv2
import numpy as np

from rgbd_calibration import ColorGeometry


def write_row(log, row):
    print(json.dumps(row, allow_nan=False), file=log, flush=True)


def poll_status(backend, stop, log, ready, errors):
    last_ts = None
    while not stop.is_set():
        sent = time.time()
        try:
            with urllib.request.urlopen(backend + "/api/status", timeout=1) as response:
                snapshot = json.load(response)
            received = time.time()
            ts = float(snapshot["ts"])
            status = snapshot["status"]
            if (status["mode"] == "mock" or not status["connected"] or
                    not any(m["unit"] == "hand" and m["online"] for m in snapshot["motors"])):
                raise ValueError("Desk does not report a connected physical hand")
            if ts != last_ts:
                write_row(log, {"sent": sent, "received": received, "snapshot": snapshot})
                last_ts = ts
                ready.set()
        except (OSError, ValueError, KeyError) as exc:
            errors.append(str(exc))
            write_row(log, {"sent": sent, "received": time.time(), "error": str(exc)})
        stop.wait(max(0, 0.02 - (time.time() - sent)))


def camera_run(args, out, rs, on_frame=None):
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 30)
    width, height = (1280, 720) if args.rgb_hd else (848, 480)
    cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, 30)
    profile = pipe.start(cfg)
    changed = []
    try:
        device = profile.get_device()
        sensors = device.query_sensors()
        for sensor in sensors:
            if sensor.supports(rs.option.global_time_enabled):
                old = sensor.get_option(rs.option.global_time_enabled)
                if not old:
                    sensor.set_option(rs.option.global_time_enabled, 1)
                    changed.append((sensor, old))
        scale = device.first_depth_sensor().get_depth_scale()
        intr = profile.get_stream(rs.stream.color).as_video_stream_profile().intrinsics
        geometry = ColorGeometry(rs, intr)
        align = rs.align(rs.stream.color)
        for _ in range(30):
            pipe.wait_for_frames()
        metadata = {
            "view": args.view, "case": args.case, "repeat": args.repeat,
            "distance_m": args.distance, "azimuth_deg": args.azimuth,
            "elevation_deg": args.elevation, "notes": args.notes,
            "camera_only": args.camera_only,
            "hold_reference_deg": args.hold_reference,
            "rgb_size": [width, height],
            "device": device.get_info(rs.camera_info.name), "depth_scale": scale,
            **geometry.metadata,
        }
        (out / "metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
        stop = threading.Event()
        ready = threading.Event()
        errors = []
        with (out / "telemetry.jsonl").open("w") as telemetry:
            worker = threading.Thread(target=poll_status, args=(
                args.backend.rstrip("/"), stop, telemetry, ready, errors))
            if not args.camera_only:
                worker.start()
            try:
                if not args.camera_only and not ready.wait(3):
                    detail = errors[-1] if errors else "no fresh snapshot"
                    raise RuntimeError(f"Desk telemetry unavailable: {detail}")
                print("Recording now.", flush=True)
                end = time.monotonic() + args.seconds
                with (out / "frames.jsonl").open("w") as log:
                    i = 0
                    while time.monotonic() < end:
                        frames = pipe.wait_for_frames()
                        arrived = time.time()
                        color = frames.get_color_frame()
                        depth = frames.get_depth_frame()
                        if not color or not depth:
                            continue
                        aligned = align.process(frames).get_depth_frame()
                        if not aligned:
                            continue
                        stem = f"{i:06d}"
                        if not cv2.imwrite(str(out / (stem + ".jpg")),
                                           geometry.rectify(np.asanyarray(color.get_data())),
                                           [cv2.IMWRITE_JPEG_QUALITY, 97]):
                            raise OSError("could not save RGB frame")
                        np.save(out / (stem + ".npy"),
                                geometry.rectify(np.asanyarray(aligned.get_data()), depth=True))
                        write_row(log, {
                            "stem": stem, "arrived": arrived,
                            "rgb_ms": color.get_timestamp(), "depth_ms": depth.get_timestamp(),
                            "rgb_domain": str(color.get_frame_timestamp_domain()),
                            "depth_domain": str(depth.get_frame_timestamp_domain()),
                            "rgb_no": color.get_frame_number(), "depth_no": depth.get_frame_number(),
                        })
                        i += 1
                        if on_frame is not None and on_frame():
                            break
                print(f"Saved {i} RGB-D frames to {out}")
            finally:
                stop.set()
                if not args.camera_only:
                    worker.join()
    finally:
        try:
            for sensor, old in changed:
                sensor.set_option(rs.option.global_time_enabled, old)
        finally:
            pipe.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--view", required=True)
    parser.add_argument("--case", required=True)
    parser.add_argument("--repeat", required=True, type=int)
    parser.add_argument("--seconds", type=float, default=12)
    parser.add_argument("--distance", type=float, required=True, help="palm distance (m)")
    parser.add_argument("--azimuth", type=float, required=True, help="degrees")
    parser.add_argument("--elevation", type=float, required=True, help="degrees")
    parser.add_argument("--notes", default="")
    parser.add_argument("--camera-only", action="store_true", help="skip Desk telemetry")
    parser.add_argument("--rgb-hd", action="store_true", help="record 1280x720 RGB at 30 Hz")
    parser.add_argument("--hold-reference", nargs=2, type=float, metavar=("PIP", "DIP"),
                        help="independently measured terminal hold angles relative to neutral (deg)")
    parser.add_argument("--backend", default="http://localhost:8000")
    args = parser.parse_args()
    if not np.isfinite([args.seconds, args.distance, args.azimuth, args.elevation]).all():
        parser.error("trial parameters must be finite")
    if args.seconds <= 0 or args.distance <= 0 or args.repeat < 1:
        parser.error("seconds, distance and repeat must be positive")
    if args.hold_reference and not np.isfinite(args.hold_reference).all():
        parser.error("hold reference must be finite")
    try:
        import pyrealsense2 as rs
    except ImportError:
        parser.exit(1, "Install pyrealsense2 on the machine connected to the camera.\n")
    try:
        args.out.mkdir(parents=True, exist_ok=False)
        camera_run(args, args.out, rs)
    except KeyboardInterrupt:
        print("Recording interrupted. Completed frames were retained.")
    except (OSError, RuntimeError) as exc:
        parser.exit(1, f"Capture failed: {exc}\n")


if __name__ == "__main__":
    main()
