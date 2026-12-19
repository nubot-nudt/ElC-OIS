#!/usr/bin/env python3
"""Check ElC-OIS outputs and measure ellipsoidal clustering on ground-truth instances.

1. Output check: every ois_framework.py output .label has one entry per point, keeps the
   close-set semantic labels, and gives an instance ID to every known-thing point.
   Unknown instances (non-background, non-thing points clustered by ElC) are counted.
2. Clustering check: the thing points (car ... motorcyclist) of each scan are clustered by
   ellipsoidal clustering alone (paper parameters rho=2.0, theta=2.0 deg, phi=7.5 deg),
   without their IDs, and compared with the SemanticKITTI ground-truth instances
   (best-IoU match for every GT instance with >= MIN_PTS points).

Usage: evaluate.py SEQ_DIR CLOSESET_DIR OUTPUT_DIR STEM [STEM ...]
"""
import os
import sys
import time

import numpy as np
from pc_cluster.ellipsoidal_clustering.build import ellipsoidalClustering

MIN_PTS = 50
IOU_THR = 0.5
RECALL_THR = 0.5
BACKGROUND = {40, 44, 48, 49, 60, 70, 72}  # road ... terrain (DS-Net label IDs)
THINGS = {10, 11, 15, 18, 20, 30, 31, 32}


def elc_labels(elc, pts):
    res = elc.ellipsoidalClustering_main(pts[:, 0].astype(np.float64), pts[:, 1].astype(np.float64),
                                         pts[:, 2].astype(np.float64), pts.shape[0])
    return np.asarray(res).reshape(-1)[:pts.shape[0]]


def main():
    if len(sys.argv) < 5:
        sys.exit(__doc__)
    seq_dir, closeset_dir, output_dir, stems = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4:]
    elc = ellipsoidalClustering.ellipsoidalClustering(2.0, 2.0, 7.5)
    ok = True
    tot_gt = tot_hit = 0
    ious = []
    for stem in stems:
        pts = np.fromfile(os.path.join(seq_dir, "velodyne", stem + ".bin"), dtype=np.float32).reshape(-1, 4)[:, :3]
        gt = np.fromfile(os.path.join(seq_dir, "labels", stem + ".label"), dtype=np.uint32)
        cs = np.fromfile(os.path.join(closeset_dir, stem + ".label"), dtype=np.uint32)
        out_path = os.path.join(output_dir, stem + ".label")
        if not os.path.isfile(out_path):
            print(f"[eval] {stem}: missing output {out_path}")
            ok = False
            continue
        out = np.fromfile(out_path, dtype=np.uint32)
        sem_cs, sem_out, ins_out = cs & 0xFFFF, out & 0xFFFF, out >> 16
        valid = out.shape[0] == pts.shape[0] and np.array_equal(sem_cs, sem_out)
        thing = np.isin(sem_cs, list(THINGS)) & ((cs >> 16) > 0)
        unknown = ~np.isin(sem_cs, list(BACKGROUND)) & ~np.isin(sem_cs, list(THINGS))
        thing_ok = bool(np.all(ins_out[thing] > 0))
        n_known = len(np.unique(ins_out[thing]))
        unk_ids = np.unique(ins_out[unknown & (ins_out > 0)])
        unk_big = sum(int(np.count_nonzero(ins_out[unknown] == i) >= MIN_PTS) for i in unk_ids)
        ok &= valid and thing_ok

        # ellipsoidal clustering alone on GT thing points
        gt_ins = gt >> 16
        t0 = time.time()
        lab = elc_labels(elc, pts[thing]) if thing.any() else np.zeros(0, dtype=int)
        dt = time.time() - t0
        g = gt_ins[thing]
        hits = n_gt = 0
        for gid in np.unique(g):
            m = g == gid
            if m.sum() < MIN_PTS:
                continue
            n_gt += 1
            best = 0.0
            for cid in np.unique(lab[m]):
                c = lab == cid
                best = max(best, np.count_nonzero(m & c) / np.count_nonzero(m | c))
            ious.append(best)
            hits += best > IOU_THR
        tot_gt += n_gt
        tot_hit += hits
        print(f"[eval] {stem}: {pts.shape[0]} pts, output {'ok' if valid else 'BAD'}, "
              f"known instances {n_known} (all thing pts labelled: {thing_ok}), "
              f"unknown instances {len(unk_ids)} ({unk_big} with >= {MIN_PTS} pts) on {int(unknown.sum())} pts | "
              f"ElC on {int(thing.sum())} thing pts: {len(np.unique(lab))} clusters, "
              f"{hits}/{n_gt} GT instances IoU>{IOU_THR}, {dt * 1000:.0f} ms", flush=True)
    recall = tot_hit / tot_gt if tot_gt else 0.0
    print(f"[eval] ElC GT-instance recovery: {tot_hit}/{tot_gt} = {recall:.3f} at IoU>{IOU_THR}, "
          f"mean best IoU {np.mean(ious) if ious else 0:.3f}")
    print(f"[eval] outputs valid: {ok}")
    return 0 if ok and recall >= RECALL_THR else 1


if __name__ == "__main__":
    sys.exit(main())
