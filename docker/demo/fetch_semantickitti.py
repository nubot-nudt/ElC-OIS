#!/usr/bin/env python3
"""Fetch a few SemanticKITTI scans (velodyne .bin + ground-truth .label).

The files are read with HTTP range requests from an ungated Hugging Face
mirror of the KITTI odometry Velodyne zip (split into two parts) and the
SemanticKITTI label zip, so only the requested members are transferred
(about 2 MB per scan). No account is needed.

Data licence: KITTI and SemanticKITTI are CC BY-NC-SA (non-commercial,
attribution); see http://www.semantic-kitti.org/dataset.html#licence.

Usage: fetch_semantickitti.py OUT_DIR [--seq 08] [--frames 0,400,800]
Writes OUT_DIR/sequences/<seq>/velodyne/*.bin and .../labels/*.label.
"""
import argparse
import io
import os
import sys
import urllib.request
import zipfile

MIRROR = os.environ.get(
    "SEMKITTI_MIRROR",
    "https://huggingface.co/datasets/WWZzz/SemanticKITTI/resolve/main")
UA = {"User-Agent": "elc-ois-docker-fetch/1.0"}


def _resolve(url):
    """Follow redirects once and return (final_url, size)."""
    req = urllib.request.Request(url, headers=dict(UA, Range="bytes=0-0"))
    with urllib.request.urlopen(req, timeout=60) as resp:  # nosec B310 (https only)
        total = resp.headers.get("Content-Range", "").split("/")[-1]
        return resp.geturl(), int(total)


class RangeFile(io.RawIOBase):
    """Read-only seekable file over the concatenation of several HTTP URLs."""

    def __init__(self, urls):
        super().__init__()
        self.parts = []
        start = 0
        for url in urls:
            final, size = _resolve(url)
            self.parts.append((start, size, final))
            start += size
        self.size = start
        self.pos = 0
        self.requests = 0
        self.bytes = 0

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, offset, whence=io.SEEK_SET):
        if whence == io.SEEK_SET:
            self.pos = offset
        elif whence == io.SEEK_CUR:
            self.pos += offset
        else:
            self.pos = self.size + offset
        return self.pos

    def _get(self, url, a, b):
        req = urllib.request.Request(url, headers=dict(UA, Range=f"bytes={a}-{b}"))
        with urllib.request.urlopen(req, timeout=120) as resp:  # nosec B310
            data = resp.read()
        self.requests += 1
        self.bytes += len(data)
        return data

    def read(self, n=-1):
        if n is None or n < 0:
            n = self.size - self.pos
        n = min(n, self.size - self.pos)
        out = bytearray()
        while n > 0:
            for start, size, url in self.parts:
                if start <= self.pos < start + size:
                    a = self.pos - start
                    b = min(size, a + n) - 1
                    chunk = self._get(url, a, b)
                    break
            else:
                break
            out += chunk
            self.pos += len(chunk)
            n -= len(chunk)
        return bytes(out)

    def readinto(self, buf):
        data = self.read(len(buf))
        buf[:len(data)] = data
        return len(data)


def extract(zf, names, out_dir, strip):
    for name in names:
        dest = os.path.join(out_dir, name[len(strip):])
        if os.path.isfile(dest):
            continue
        os.makedirs(os.path.dirname(dest), exist_ok=True)
        with zf.open(name) as src:
            data = src.read()
        with open(dest + ".part", "wb") as dst:
            dst.write(data)
        os.replace(dest + ".part", dest)
        print(f"[fetch] {name} ({len(data)} bytes)", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("out_dir")
    ap.add_argument("--seq", default="08")
    ap.add_argument("--frames", default="0,400,800,1200,1600,2000,2400,2800,3200,3600")
    args = ap.parse_args()
    frames = [int(f) for f in args.frames.split(",") if f.strip()]
    stems = [f"{f:06d}" for f in frames]

    vel = RangeFile([f"{MIRROR}/velodyne_part.00", f"{MIRROR}/velodyne_part.01"])
    with zipfile.ZipFile(vel) as zf:
        names = [f"dataset/sequences/{args.seq}/velodyne/{s}.bin" for s in stems]
        missing = set(names) - set(zf.namelist())
        if missing:
            sys.exit(f"[fetch] not in velodyne zip: {sorted(missing)[:3]}")
        extract(zf, names, args.out_dir, "dataset/")
    lab = RangeFile([f"{MIRROR}/data_odometry_labels.zip"])
    with zipfile.ZipFile(lab) as zf:
        names = [f"dataset/sequences/{args.seq}/labels/{s}.label" for s in stems]
        extract(zf, names, args.out_dir, "dataset/")
    print(f"[fetch] done: {len(stems)} scans, {vel.requests + lab.requests} range requests, "
          f"{(vel.bytes + lab.bytes) / 1e6:.1f} MB transferred", flush=True)


if __name__ == "__main__":
    main()
