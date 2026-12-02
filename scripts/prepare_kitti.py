"""Validate KITTI stereo inputs and write a ground-truth-free frame manifest."""
import argparse
import csv
import math
import os
from pathlib import Path
import statistics
import struct


def load_timestamps(path):
    values = [float(line) for line in path.read_text().splitlines() if line.strip()]
    if len(values) < 2 or any(not math.isfinite(t) or t < 0 for t in values):
        raise ValueError("At least two finite, nonnegative timestamps are required")
    if any(b <= a for a, b in zip(values, values[1:])):
        raise ValueError("Timestamps must be strictly increasing")
    return values


def load_calibration(path):
    matrices = {}
    for line in path.read_text().splitlines():
        key, separator, value = line.partition(":")
        if separator and key in ("P0", "P1"):
            matrices[key] = [float(x) for x in value.split()]
    if any(len(matrices.get(key, [])) != 12 for key in ("P0", "P1")):
        raise ValueError("KITTI calibration must contain 3x4 P0 and P1 projections")
    left, right = matrices["P0"], matrices["P1"]
    if not all(math.isfinite(v) for v in left + right):
        raise ValueError("Nonfinite camera calibration")
    if left[0] <= 0 or left[5] <= 0 or right[0] <= 0:
        raise ValueError("Camera focal lengths must be positive")
    if any(abs(left[index] - right[index]) > 1e-4 for index in (0, 2, 5, 6)):
        raise ValueError("This adapter requires matching rectified stereo intrinsics")
    baseline = left[3] / left[0] - right[3] / right[0]
    if baseline <= 0:
        raise ValueError("Stereo baseline must be positive with the declared left/right ordering")
    return {"fx": left[0], "fy": left[5], "cx": left[2], "cy": left[6], "baseline_m": baseline}


def png_size(path):
    with path.open("rb") as stream:
        header = stream.read(24)
    if len(header) != 24 or header[:8] != b"\x89PNG\r\n\x1a\n" or header[12:16] != b"IHDR":
        raise ValueError(f"Invalid PNG header: {path}")
    return struct.unpack(">II", header[16:24])


def prepare(sequence_dir, output, max_frames=None):
    sequence_dir, output = sequence_dir.resolve(), output.resolve()
    timestamps = load_timestamps(sequence_dir / "times.txt")
    calibration = load_calibration(sequence_dir / "calib.txt")
    if max_frames is not None and max_frames <= 0:
        raise ValueError("Frame limit must be positive")
    count = min(len(timestamps), max_frames) if max_frames else len(timestamps)
    frames, dimensions = [], None
    for index, timestamp in enumerate(timestamps[:count]):
        left = sequence_dir / "image_0" / f"{index:06}.png"
        right = sequence_dir / "image_1" / f"{index:06}.png"
        for path in (left, right):
            size = png_size(path)
            if dimensions is None:
                dimensions = size
            if size != dimensions:
                raise ValueError(f"Stereo image dimensions do not match: {path}")
        frames.append((index, timestamp, left, right))
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("frame_id", "timestamp_s", "left_path", "right_path"))
        for index, timestamp, left, right in frames:
            writer.writerow((index, f"{timestamp:.9f}", Path(os.path.relpath(left, output.parent)).as_posix(), Path(os.path.relpath(right, output.parent)).as_posix()))
    width, height = dimensions
    fps = 1.0 / statistics.median(b - a for a, b in zip(timestamps, timestamps[1:]))
    settings = output.with_suffix(".yaml")
    settings.write_text(f'''%YAML:1.0
File.version: "1.0"
Camera.type: "Rectified"
Camera1.fx: {calibration["fx"]:.10f}
Camera1.fy: {calibration["fy"]:.10f}
Camera1.cx: {calibration["cx"]:.10f}
Camera1.cy: {calibration["cy"]:.10f}
Camera.width: {width}
Camera.height: {height}
Camera.fps: {round(fps)}
Camera.RGB: 0
Stereo.b: {calibration["baseline_m"]:.10f}
Stereo.ThDepth: 35.0
ORBextractor.nFeatures: 2000
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 20
ORBextractor.minThFAST: 7
Viewer.KeyFrameSize: 0.6
Viewer.KeyFrameLineWidth: 2.0
Viewer.GraphLineWidth: 1.0
Viewer.PointSize: 2.0
Viewer.CameraSize: 0.7
Viewer.CameraLineWidth: 3.0
Viewer.ViewpointX: 0.0
Viewer.ViewpointY: -100.0
Viewer.ViewpointZ: -0.1
Viewer.ViewpointF: 2000.0
''')
    return {"frames": count, "manifest": str(output), "settings": str(settings), "width": width, "height": height,
            "nominal_fps": round(fps), "median_timestamp_fps": fps, **calibration}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--max-frames", type=int)
    args = parser.parse_args()
    print(prepare(args.sequence_dir, args.output, args.max_frames))


if __name__ == "__main__":
    main()
