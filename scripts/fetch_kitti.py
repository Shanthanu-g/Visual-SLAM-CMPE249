"""Fetch selected KITTI grayscale stereo frames from the official public archive.

HTTP ranges avoid downloading the entire 23 GB archive. ZIP CRCs are checked
before each file is installed. Dataset license: https://www.cvlibs.net/datasets/kitti/
"""
import argparse
from collections import OrderedDict
import datetime
import hashlib
import http.client
import io
import json
from pathlib import Path, PurePosixPath
import re
import time
import urllib.error
import urllib.request
import zipfile
import zlib

BASE = "https://s3.eu-central-1.amazonaws.com/avg-kitti/"


def request_bytes(request, limit=None, status=None, content_range=None):
    for attempt in range(4):
        try:
            with urllib.request.urlopen(request, timeout=60) as response:
                if status is not None and response.status != status:
                    raise ValueError("Server did not honor the HTTP range request")
                if content_range is not None and response.headers.get("Content-Range") != content_range:
                    raise ValueError("Unexpected HTTP Content-Range")
                data = response.read() if limit is None else response.read(limit + 1)
                if limit is not None and len(data) != limit:
                    raise OSError("Incomplete HTTP range response")
                return data
        except (OSError, http.client.HTTPException) as error:
            if isinstance(error, urllib.error.HTTPError) and error.code < 500 and error.code != 429:
                raise
            if attempt == 3:
                raise
            print(f"Retrying interrupted download ({attempt + 1}/3): {error}", flush=True)
            time.sleep(2 ** attempt)


class RangeReader(io.RawIOBase):
    def __init__(self, url, block_size=8 * 1024 * 1024):
        self.url, self.block_size, self.position = url, block_size, 0
        with urllib.request.urlopen(urllib.request.Request(url, method="HEAD"), timeout=60) as response:
            self.size = int(response.headers["Content-Length"])
            self.etag = response.headers["ETag"]
        self.cache = OrderedDict()
        self.downloaded = 0

    def seekable(self):
        return True

    def readable(self):
        return True

    def tell(self):
        return self.position

    def seek(self, offset, whence=io.SEEK_SET):
        target = offset if whence == io.SEEK_SET else self.position + offset if whence == io.SEEK_CUR else self.size + offset
        if target < 0:
            raise ValueError("Negative archive offset")
        self.position = target
        return target

    def read(self, size=-1):
        end = self.size if size < 0 else min(self.size, self.position + size)
        parts = []
        while self.position < end:
            block_index = self.position // self.block_size
            if block_index not in self.cache:
                start = block_index * self.block_size
                stop = min(start + self.block_size, self.size) - 1
                request = urllib.request.Request(self.url, headers={"Range": f"bytes={start}-{stop}", "If-Match": self.etag})
                data = request_bytes(request, limit=stop - start + 1, status=206,
                                     content_range=f"bytes {start}-{stop}/{self.size}")
                self.downloaded += len(data)
                self.cache[block_index] = data
                if len(self.cache) > 8:
                    self.cache.popitem(last=False)
            self.cache.move_to_end(block_index)
            data = self.cache[block_index]
            offset = self.position % self.block_size
            count = min(end - self.position, len(data) - offset)
            parts.append(data[offset:offset + count])
            self.position += count
        return b"".join(parts)


def install_member(archive, info, output):
    relative = PurePosixPath(info.filename)
    if relative.is_absolute() or ".." in relative.parts or "\\" in info.filename:
        raise ValueError(f"Unsafe archive member: {info.filename}")
    destination = output.joinpath(*relative.parts)
    if not destination.resolve().is_relative_to(output.resolve()):
        raise ValueError("Archive member escaped the dataset directory")
    if destination.exists():
        data = destination.read_bytes()
        if len(data) == info.file_size and zlib.crc32(data) == info.CRC:
            return
        raise FileExistsError(f"Existing dataset file has different content: {destination}")
    data = archive.read(info)  # ZipFile validates the member CRC.
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_name(destination.name + ".part")
    temporary.write_bytes(data)
    temporary.replace(destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", default="07", choices=[f"{i:02}" for i in range(11)])
    parser.add_argument("--frames", type=int, default=300, help="Prefix frame count; 0 downloads the complete sequence")
    parser.add_argument("--output", type=Path, default=Path("data/kitti"))
    args = parser.parse_args()
    if args.frames < 0:
        parser.error("--frames must be nonnegative")
    args.output.mkdir(parents=True, exist_ok=True)
    archives = {}
    sequence_prefix = f"dataset/sequences/{args.sequence}/"
    for filename in ("data_odometry_calib.zip", "data_odometry_poses.zip"):
        print(f"Fetching {filename}", flush=True)
        data = request_bytes(BASE + filename)
        archives[filename] = {"sha256": hashlib.sha256(data).hexdigest()}
        with zipfile.ZipFile(io.BytesIO(data)) as archive:
            for info in archive.infolist():
                if not info.is_dir() and (info.filename.startswith(sequence_prefix) or info.filename == f"dataset/poses/{args.sequence}.txt"):
                    install_member(archive, info, args.output)
    print("Reading the stereo archive directory using HTTP ranges", flush=True)
    remote = RangeReader(BASE + "data_odometry_gray.zip")
    with zipfile.ZipFile(remote) as archive:
        members = []
        for info in archive.infolist():
            if info.is_dir() or not info.filename.startswith(sequence_prefix):
                continue
            match = re.fullmatch(re.escape(sequence_prefix) + r"image_[01]/(\d{6})\.png", info.filename)
            if match and (args.frames == 0 or int(match.group(1)) < args.frames):
                members.append(info)
            elif info.filename == sequence_prefix + "times.txt":
                members.append(info)
        if not members:
            raise ValueError("No matching KITTI frames in the archive")
        members.sort(key=lambda info: info.header_offset)
        for index, info in enumerate(members, 1):
            install_member(archive, info, args.output)
            if index % 100 == 0 or index == len(members):
                print(f"Verified {index}/{len(members)} members; fetched {remote.downloaded / 1024**2:.1f} MiB", flush=True)
    archives["data_odometry_gray.zip"] = {"etag": remote.etag, "archive_bytes": remote.size, "transferred_bytes": remote.downloaded}
    manifest = {"source": BASE, "sequence": args.sequence, "prefix_frames_requested": args.frames,
                "fetched_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(), "archives": archives}
    (args.output / f"download-{args.sequence}.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"KITTI inputs ready in {args.output.resolve()}", flush=True)


if __name__ == "__main__":
    main()
