#!/usr/bin/env python3
"""Write SemanticKITTI ground truth as a stand-in for DS-Net close-set predictions.

The authors' DS-Net / Panoptic-PolarNet result files are not downloadable without
OneDrive/Baidu access, so the demo uses an "oracle" close-set input: each ground-truth
label is mapped to the 19 SemanticKITTI training classes and back to the raw label
IDs that DS-Net writes (learning_map, then learning_map_inv of semantic-kitti.yaml).
Instance IDs are kept only for the eight thing classes (car ... motorcyclist).

Usage: make_oracle_labels.py LABEL_DIR OUT_DIR STEM [STEM ...]
"""
import os
import sys

import numpy as np

# semantic-kitti.yaml (github.com/PRBonn/semantic-kitti-api), learning_map
LEARNING_MAP = {0: 0, 1: 0, 10: 1, 11: 2, 13: 5, 15: 3, 16: 5, 18: 4, 20: 5, 30: 6, 31: 7,
                32: 8, 40: 9, 44: 10, 48: 11, 49: 12, 50: 13, 51: 14, 52: 0, 60: 9, 70: 15,
                71: 16, 72: 17, 80: 18, 81: 19, 99: 0, 252: 1, 253: 7, 254: 6, 255: 8,
                256: 5, 257: 5, 258: 4, 259: 5}
# learning_map_inv
LEARNING_MAP_INV = {0: 0, 1: 10, 2: 11, 3: 15, 4: 18, 5: 20, 6: 30, 7: 31, 8: 32, 9: 40,
                    10: 44, 11: 48, 12: 49, 13: 50, 14: 51, 15: 70, 16: 71, 17: 72, 18: 80,
                    19: 81}


def to_closeset(raw):
    sem_raw = raw & 0xFFFF
    inst = raw >> 16
    lut = np.zeros(0x10000, dtype=np.uint32)
    for k, v in LEARNING_MAP.items():
        lut[k] = LEARNING_MAP_INV[v]
    train = np.zeros(0x10000, dtype=np.uint32)
    for k, v in LEARNING_MAP.items():
        train[k] = v
    sem = lut[sem_raw]
    thing = (train[sem_raw] >= 1) & (train[sem_raw] <= 8)
    inst = np.where(thing, inst, 0).astype(np.uint32)
    return sem | (inst << 16)


def main():
    if len(sys.argv) < 4:
        sys.exit(__doc__)
    label_dir, out_dir, stems = sys.argv[1], sys.argv[2], sys.argv[3:]
    os.makedirs(out_dir, exist_ok=True)
    for stem in stems:
        raw = np.fromfile(os.path.join(label_dir, stem + ".label"), dtype=np.uint32)
        to_closeset(raw).astype(np.uint32).tofile(os.path.join(out_dir, stem + ".label"))
    print(f"[oracle] wrote {len(stems)} close-set label files to {out_dir}")


if __name__ == "__main__":
    main()
