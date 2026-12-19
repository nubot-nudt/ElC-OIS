---
venue: IROS
year: 2023
repo: nubot-nudt__ElC-OIS
url: https://github.com/nubot-nudt/ElC-OIS
commit: 0dc78e1
paper: "ElC-OIS: Ellipsoidal Clustering for Open-World Instance Segmentation on LiDAR Data"
languages: Python, C++
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/demo/run_demo.sh, docker/demo/fetch_semantickitti.py, docker/demo/make_oracle_labels.py, docker/demo/evaluate.py
base_image: ubuntu:20.04
gpu_required: "no"
data: "downloaded: 10 SemanticKITTI seq-08 scans + GT labels (frames 0,400,...,3600) by HTTP range requests from an ungated Hugging Face mirror (WWZzz/SemanticKITTI, CC BY-NC-SA), 25.7 MB transferred; authors' DS-Net/Panoptic-PolarNet close-set predictions (OneDrive/Baidu) not obtainable"
demo: "ois_framework.py (ellipsoidal clustering of unknown points + diffuse-search refinement, --use_refinement) on 10 seq-08 scans with SemanticKITTI GT as oracle close-set input in DS-Net label space; output check + ElC alone scored against GT thing instances"
run_command: "docker build -t osrr/nubot-nudt__elc-ois:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --user $(id -u):$(id -g) -v $PWD/data:/data osrr/nubot-nudt__elc-ois:demo"
result: partial
result_detail: "10 SemanticKITTI seq-08 scans: ois_framework.py wrote valid labels for all 10 (semantics kept, every known-thing point labelled, 157-496 unknown instances per scan, ElC 9-142 ms, refinement 0.06-1.4 s per scan on 3 CPUs); ElC alone recovers 76/78 GT thing instances (>=50 pts) at IoU>0.5, mean best IoU 0.936; [demo] RESULT: PASS. Oracle GT instead of DS-Net predictions, so the paper's open-world benchmark numbers are not reproduced"
fixes: "apt PCL 1.10 instead of PCL 1.11.1 source build; pybind11 pinned v2.10.4; pip upgraded to 24.0 so focal sees open3d 0.17.0 wheels; close-set predictions replaced by GT mapped to DS-Net label IDs (learning_map + learning_map_inv); per-run dataset dir with symlinks since ois_framework.py processes every scan in velodyne/; run with --user so the cached /data mount is writable"
image_size: 5.19 GB
build_minutes: 6
work_minutes: 40
date: "2026-12-19"
---

## Summary

ElC-OIS segments open-world instances in LiDAR scans. A close-set panoptic network (DS-Net or
Panoptic-PolarNet, not in the repo) gives background and known instances. The remaining points
are grouped by **ellipsoidal clustering** (ElC, C++/PCL/pybind11), and the known instances are refined
by diffuse searching plus a second ElC pass. The C++ module and the Python pipeline build in
Ubuntu 20.04 and run on CPU. The authors' close-set predictions are on OneDrive (anonymous API
returns `unauthenticated`, share URL 403) and Baidu (account needed), so I could not get them.
The demo therefore feeds SemanticKITTI ground truth, converted to DS-Net's label IDs, as an
"oracle" close-set input. The full pipeline then runs on 10 real seq-08 scans. Ellipsoidal clustering
alone recovers 76/78 ground-truth thing instances at IoU > 0.5. Result: **partial**. The pipeline
and the clustering are shown working on real data, but the paper's benchmark (DS-Net/PolarNet
input, CodaLab hidden test set) is not reproduced.

## Repository

- `ois_framework.py`: the whole pipeline. It reads `--dataset_dir <kitti>/sequences/<seq>/velodyne`
  and `closeset_PS_labels/<model>/<seq>/predictions` (relative to the working directory), and writes
  `output/sequences/<seq>/predictions/*.label`. ElC parameters are hard-coded as (rho, theta, phi) = (2.0, 2.0, 7.5).
- `pc_cluster/ellipsoidal_clustering/main.cpp`: ElC (PCL KdTree region growing with an
  anisotropic ellipsoid whose azimuth/elevation axes grow with range, then Boost.Graph connected
  components). It returns a fixed 64x2048 ID matrix.
- `installation.sh`: apt packages, a PCL 1.11.1 source build and a pybind11 clone. No Dockerfile, no tests, no sample data.
- No neural-network training. The close-set networks are external, and only their outputs are used.

## Steps

1. Read the README, `installation.sh`, `ois_framework.py` and `main.cpp`. The pipeline needs KITTI velodyne
   scans and the authors' DS-Net/PolarNet prediction zip.
2. Authors' predictions: `curl -IL https://1drv.ms/u/s!Ak0LoGJ7lhUTixWrbGT_3knI1F-T` gives 301, then
   `onedrive.live.com ... migratedtospo=true` gives **403**. `api.onedrive.com/v1.0/shares/u!<b64>/root` gives
   `{"error":{"code":"unauthenticated"}}`. Baidu Netdisk needs an account. Not obtainable.
3. LiDAR data. I did not use KITTI's own download links (they need a KITTI account). The unofficial Hugging Face dataset `WWZzz/SemanticKITTI`
   (ungated, no login) holds the KITTI odometry velodyne zip split into `velodyne_part.00/.01`
   (42.9 + 41.8 GB) and the SemanticKITTI `data_odometry_labels.zip` (179 MB). Its README carries
   the SemanticKITTI licence (CC BY-NC-SA: free to share for non-commercial use, with credit).
   `docker/demo/fetch_semantickitti.py` presents both parts as one seekable HTTP-range file to
   Python's `zipfile`, so it reads only the central directory and the wanted members. Ten scans
   plus labels took 79 requests and 25.7 MB. The point counts match the label counts (123389 for 000000).
4. Dockerfile on `ubuntu:20.04`: apt `libpcl-dev` (PCL 1.10) replaces the PCL 1.11.1 source
   build, pybind11 is pinned to v2.10.4, and the module is built with `cmake --build -j3`. First build error:
   `ERROR: Could not find a version that satisfies the requirement open3d==0.17.0 (from versions: 0.10.0.0 ... 0.13.0)`.
   focal's pip 20.0 does not see manylinux_2_27 wheels. Fix: `pip install pip==24.0` first.
   The second build succeeded. The import check prints the `ellipsoidalClustering...cpython-38` module.
5. `docker/demo/make_oracle_labels.py` maps the raw GT labels to the 19 training classes and back
   (`learning_map`, then `learning_map_inv` of semantic-kitti.yaml). These are exactly the raw IDs that DS-Net writes and that the
   repo's `dsnet_inv_label_dict_exclude` (`ois_framework.py:29-30`, looked up at line 72) accepts. The raw GT has IDs such as 1, 52, 99 and 252-259
   that are not in that dictionary and would raise `KeyError` there. GT instance IDs are kept only for the 8 thing classes.
6. `docker/demo/run_demo.sh` fetches the scans (cached in `$DATA_DIR`). It builds a per-run dataset dir of
   symlinks, because `ois_framework.py` processes every file in `velodyne/`. Then it writes the oracle labels, runs
   `ois_framework.py --target_set val --panoptic_segmentation_result DS-net --use_refinement`
   in a `mktemp` working directory, and runs `evaluate.py`.
7. `evaluate.py` checks each output: it has one label per point, the semantics are unchanged, and every known-thing
   point has an instance. It counts the unknown instances. It also runs ElC alone (paper parameters) on the
   GT thing points without their IDs and matches the clusters to the GT instances with >= 50 points (best IoU).
   PASS needs valid outputs and a recall of at least 0.5 at IoU > 0.5. I fixed these thresholds before the first run.
8. First run as the image's user `elc` (uid 1000) on a host directory owned by uid 1003 failed with `PermissionError`.
   I documented `--user $(id -u):$(id -g)`. A run without a mount, as the non-root image user, also passes (2 scans).
   All runs used `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`, and the build used `MAKEFLAGS=-j3` and `cmake --build -j3`.
   The host GPU is down, but none is needed. pyflakes is clean on `docker/demo/*.py`.

## Result

```
[fetch] done: 10 scans, 79 range requests, 25.7 MB transferred
[oracle] wrote 10 close-set label files to /tmp/tmp.N46orUlVui/closeset_PS_labels/DS-net/08/predictions
0.011120319366455078 seconds for frame 000000.bin by ElC.
0.1479024887084961 seconds for frame 000000.bin by refinement.
...
0.08021235466003418 seconds for frame 003600.bin by ElC.
1.3852910995483398 seconds for frame 003600.bin by refinement.
[eval] 000000: 123389 pts, output ok, known instances 11 (all thing pts labelled: True), unknown instances 496 (58 with >= 50 pts) on 15084 pts | ElC on 1712 thing pts: 23 clusters, 5/5 GT instances IoU>0.5, 4 ms
[eval] 001200: 118684 pts, output ok, known instances 23 (all thing pts labelled: True), unknown instances 181 (30 with >= 50 pts) on 17013 pts | ElC on 11152 thing pts: 49 clusters, 15/15 GT instances IoU>0.5, 29 ms
[eval] 002400: 117429 pts, output ok, known instances 22 (all thing pts labelled: True), unknown instances 157 (36 with >= 50 pts) on 65779 pts | ElC on 10211 thing pts: 41 clusters, 11/11 GT instances IoU>0.5, 21 ms
[eval] 002800: 123307 pts, output ok, known instances 21 (all thing pts labelled: True), unknown instances 274 (37 with >= 50 pts) on 24719 pts | ElC on 7607 thing pts: 28 clusters, 10/11 GT instances IoU>0.5, 10 ms
[eval] 003600: 120284 pts, output ok, known instances 15 (all thing pts labelled: True), unknown instances 160 (29 with >= 50 pts) on 38157 pts | ElC on 13898 thing pts: 28 clusters, 9/10 GT instances IoU>0.5, 38 ms
[eval] ElC GT-instance recovery: 76/78 = 0.974 at IoU>0.5, mean best IoU 0.936
[eval] outputs valid: True
[demo] RESULT: PASS
```
(Run time 44 s including the download. A second run with the cache took the same path and printed identical numbers.)

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/nubot-nudt__ElC-OIS.git
cd nubot-nudt__ElC-OIS
docker build -t osrr/nubot-nudt__elc-ois:demo .
mkdir -p data
docker run --rm --cpus=3 --user "$(id -u):$(id -g)" -v "$PWD/data:/data" osrr/nubot-nudt__elc-ois:demo
# other frames: add -e FRAMES=0,100,200 ; keep results: -e OUT_DIR=/data/out
```
With the authors' close-set zip (if you can get it) unzipped into `<closeset>` and KITTI in `<kitti>`:
```
docker run --rm -v <kitti>:/kitti -v <closeset>:/work/closeset_PS_labels -v <out>:/work/output -w /work \
  --user "$(id -u):$(id -g)" osrr/nubot-nudt__elc-ois:demo python3 /opt/elc-ois/ois_framework.py \
  --dataset_dir /kitti/sequences --target_set val --panoptic_segmentation_result DS-net --use_refinement
```

## Limitations / notes

- **Oracle input.** The close-set panoptic input is SemanticKITTI ground truth, not DS-Net/PolarNet
  predictions. So the known instances start out perfect, and the background removal is exact. The paper's
  numbers (CodaLab open-world benchmark, hidden test labels) are not reproduced. Running DS-Net
  myself would need spconv/CUDA (the GPU is down) and its own weights, and I did not attempt it.
- The ElC recovery score (76/78) measures the clustering only on GT thing points. It is not a paper metric.
  Unknown-class points (building, pole, trunk, fence, sign, unlabelled) have no GT instances, so the unknown
  instances (157-496 per scan, most of them small) are counted but not scored.
- Data: 10 of 4071 seq-08 scans, from a third-party Hugging Face mirror of KITTI/SemanticKITTI.
  The licence is CC BY-NC-SA (non-commercial). Users should still cite and respect the KITTI/SemanticKITTI terms.
- Code notes (upstream not modified): `main.cpp:131` compares `nn_distances` from PCL `radiusSearch` (line 102), which are
  squared distances, with `min_axis`, which is not squared. The 64x2048 output matrix (`main.cpp:43-46`, filled at lines 152-154)
  limits one call to 131072 points. `--minimum_points` and `--max_diffusing_times` (`ois_framework.py:12`, `:17`)
  are parsed as strings when given on the command line (no `type=int`).
- The image is 5.19 GB, because `libpcl-dev` pulls in VTK/Qt.

## Reviewer note (2026-12-19)
Verified: the run log (`ElC GT-instance recovery: 76/78 = 0.974 at IoU>0.5, mean best IoU 0.936`, `[demo] RESULT: PASS`), and the first run log gives the same. `ois_framework.py:12/17` define `--minimum_points` and `--max_diffusing_times` without `type=int`. Also verified: `main.cpp:131` (`if (nn_distances.at(i) <= min_axis)`) compares the squared distances returned by `radiusSearch` (line 102) with the non-squared `min_axis`. Partial stands: the close-set input is SemanticKITTI ground truth (an oracle) instead of DS-Net predictions, which could not be downloaded; the recovery metric is the agent's own; no benchmark score. Data comes from a third-party ungated Hugging Face mirror (WWZzz/SemanticKITTI, CC BY-NC-SA per its README), not from the official KITTI download.
