---
venue: ICRA
year: 2026
repo: NKU-MobFly-Robotics__RipNeon
url: https://github.com/NKU-MobFly-Robotics/RipNeon
commit: 4cdfa70
paper: "RIPNEON: Memory-Lite and Computation-Efficient Occupancy Mapping via Block Read-Write and Key Grids Expansion"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/analyze.py, docker/fetch_data.sh
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: downloaded authors' kitti_04.bag (KITTI odometry seq 04, 271 scans, 402 MB zip from their Google Drive)
demo: two headless pbmap_test runs on the authors' KITTI 04 bag (upstream 17x17x5 local block set and 33x33x5), reporting update time, map memory, blocks swapped to disk, and voxel agreement of the two saved maps
run_command: docker build -t osrr/nku-mobfly-robotics__ripneon:demo . && docker run --rm -v <data>:/data:ro osrr/nku-mobfly-robotics__ripneon:demo
result: partial
result_detail: "KITTI 04, 3 runs (0.5x, 0.5x, 1.0x): 271/271 scans mapped, update mean 33.8-34.0 ms (max <=80 ms) on 3 CPUs; map memory constant 56.0 MiB with 17x17x5 blocks vs 209.5 MiB with 33x33x5; 2486 of 2873 blocks swapped to disk while mapping; the two maps agree on 100.00 % of 7.26 M voxels (occupied IoU 99.99 %); paper text not available, so no paper numbers compared"
fixes: apt source snapshots.ros.org (403) -> packages.ros.org with current ros.key; catkin_simple cloned and pinned (0e62848); RViz removed (node run directly, voxel/frontier markers off); PointBlock/Path and Computation/dir overridden from /home/charliedog/... to writable output dirs
image_size: 4.01 GB
build_minutes: 2
work_minutes: 35
date: "2026-12-21"
---

## Summary

RIPNEON (ICRA 2026) is a ROS 1 Noetic occupancy-mapping library that keeps a bounded local set of voxel blocks in
memory and swaps the rest to disk. The repo has no Dockerfile; I added one (Noetic, CPU only, headless) and a demo
that maps the authors' own KITTI sequence 04 bag twice with the upstream parameters: once with the upstream local
working set (17x17x5 blocks of 20^3 voxels at 0.25 m) and once with a 33x33x5 set. All 271 scans are mapped in each
run at about 34 ms per scan on 3 CPUs, the map memory reported by the node stays at 56.0 MiB (vs 209.5 MiB for the
larger set), 2486 block files are written to disk while mapping, and the two maps saved on disk agree on 100.00 %
of the voxels known in both. The demo prints `[demo] RESULT: PASS` in all three runs. The result is **partial**
because the paper's text could not be obtained (no arXiv version; IEEE Xplore only), so none of its numbers (memory
and time vs other maps, accuracy) could be compared, and no baseline maps (OctoMap etc.) were run.

## Repository

- `RipNeon/` map library (`ripneon_map.cpp` 1841 lines, `voxel_io.cpp`, `raycast.cpp`); `data_statistics/` timing
  and memory logger; `Test/` nodes (`pbmap_test`, `accuracy_check`, ...), launch files (all start RViz) and
  per-dataset YAMLs whose `PointBlock/Path` and `Computation/dir` point to `/home/charliedog/...`.
- README links a Google Drive folder with `kitti_01.zip` (1.4 GB), `kitti_04.zip` (402 MB), `kitti_07.zip`
  (1.6 GB), `kitti_09.zip` (2.3 GB) and `skateboarding.zip` (4.1 GB). Each holds a bag with `/velodyne_points`
  and `/gt_pose`. They download without login; KITTI itself was not fetched from its registration site.
- No tests, no evaluation script with expected numbers, no reference outputs.

## Steps

1. Read README, CMake/package files, `Test/src/pbmap_test.cpp`, `RipNeon/src/ripneon_map.cpp` and `voxel_io.cpp`.
   The paper could not be found as a preprint (arXiv API searches by title words and authors; web search: no hit),
   so there is no table to target. The DOI 10.1109/ICRA57385.2026.11695924 is behind IEEE Xplore.
2. Data: listed the Drive folder (embeddedfolderview) and downloaded `kitti_04.zip` (421,464,735 bytes) as the
   smallest bag; `rosbag info`: 28.1 s, 271 `/velodyne_points` + 271 `/gt_pose`.
3. Pass criterion, written before the first run (the paper's numbers being unavailable, it checks the method's
   design claims on the authors' data):
   (a) >= 95 % of the 271 scans mapped in both runs; (b) the local set shifts (`t_r_num > 0`); (c) the map memory
   reported by the node (`Ripneon::GetMemory`, `ripneon_map.cpp:1433`) stays within the local-set bound
   (blocks x 8000 voxels x 7 bytes = 77.2 MiB for 17x17x5) and (d) below the 33x33x5 run; (e) the two maps
   saved on disk agree (occupied vs free) on >= 90 % of voxels known in both.
   After the first run I added one stricter check, (f) block files written to disk while mapping > 0 (files with
   an mtime more than 2 s before the final `SaveAll`), because `t_r_num` counts `ResetLocalMap` calls that move
   the local set (`pbmap_test.cpp`), not disk reads. No check was relaxed.
4. Dockerfile on `ros:noetic-perception-focal`: the base image's ROS apt source fails (snapshots.ros.org 403), so
   it is replaced by packages.ros.org with the current `ros.key`; `catkin_simple` is cloned at 0e62848;
   `catkin_make -DCMAKE_BUILD_TYPE=Release -j3`. Built at the first attempt in about 1 minute; 2 compiler warnings, no `-march=native`.
5. `docker/run_demo.sh`: starts roscore, loads `color/Paranoid.yaml` and `Test/resource/pbmap_kitti04.yaml`
   into `/pbmap_test`, overrides only `PointBlock/Path`, `Computation/dir`, `show_voxel`/`show_frontier` (false,
   no RViz) and, in the second run, `LocalBlockNumX/Y` = 33; runs the `pbmap_test` binary with the launch file's
   remaps, plays the bag with `--clock` (default 0.5x), waits until the processed-scan count is stable, reads
   `VmHWM`, sends SIGINT (the node prints its statistics and `SaveAll` writes the remaining blocks).
   `docker/analyze.py` parses the logs and decodes the 2-bit block files (`voxel_io.cpp:4-56`) to compare maps.
6. First run: everything worked; a harmless `grep: node.log: No such file` race was fixed by creating the log
   first. Runs as the non-root user `ripneon`. Run 2 (0.5x) and run 3 (1.0x, real time) after the final edits.
   The container was limited to 3 CPUs (`docker run --cpus=3`; `nproc` inside shows the host's count), CPU only,
   `thread_num` 8 as upstream.

## Result

Run 2 (0.5x):

```
[demo] small (17x17x5 blocks): scans 271/271, update mean 34.0 ms, max 76.0 ms; local-set shifts 79 (mean 1.5 ms); map memory max 56.0 MiB (bound 77.2 MiB), last 56.0 MiB; peak RSS 791.3 MiB; 2873 block files on disk (5611 KiB), 2486 of them written while mapping
[demo] large (33x33x5 blocks): scans 271/271, update mean 36.0 ms, max 77.4 ms; local-set shifts 79 (mean 3.2 ms); map memory max 209.5 MiB (bound 290.8 MiB), last 209.4 MiB; peak RSS 1085.7 MiB; 2873 block files on disk (5611 KiB), 2215 of them written while mapping
[demo] small vs large map: 2873 common blocks, 7261216 voxels known in both, occupied/free agreement 100.00 %, occupied IoU 99.99 %
[demo] check: all scans processed (>=95 %) in both runs                    ok
[demo] check: local set shifted (t_r_num > 0) in the small run             ok
[demo] check: block files written to disk while mapping in the small run   ok
[demo] check: small-run map memory within its local-set bound              ok
[demo] check: small-run map memory below the large run                     ok
[demo] check: maps agree on >= 90 % of voxels known in both                ok
[demo] RESULT: PASS
```

All runs:

| Run | Rate | Local set | Scans | Update mean / max (ms) | Map memory (MiB) | Peak RSS (MiB) | Blocks swapped while mapping / total | Agreement / occ. IoU |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 0.5x | 17x17x5 | 271/271 | 33.9 / 78.6 | 56.0 | 790.9 | 2486 / 2873 (recomputed afterwards with `analyze.py`) | 100.00 % / 99.99 % |
| 1 | 0.5x | 33x33x5 | 271/271 | 34.6 / 84.0 | 209.5 | 1081.8 | 2215 / 2873 | |
| 2 | 0.5x | 17x17x5 | 271/271 | 34.0 / 76.0 | 56.0 | 791.3 | 2486 / 2873 | 100.00 % / 99.99 % |
| 2 | 0.5x | 33x33x5 | 271/271 | 36.0 / 77.4 | 209.5 | 1085.7 | 2215 / 2873 | |
| 3 | 1.0x | 17x17x5 | 271/271 | 33.8 / 79.7 | 56.0 | 793.2 | 2486 / 2873 | 100.00 % / 99.99 % |
| 3 | 1.0x | 33x33x5 | 271/271 | 34.7 / 77.9 | 209.5 | 1076.8 | 2215 / 2873 | |

Paper numbers: not available (paper text not obtained), so there is no paper-vs-ours table.

Ratios on this host (3 CPUs): the 33x33x5 set (3.77x the blocks) uses 3.74x the map memory and the per-scan update
is only 2-6 % slower; the saved map is the same to 99.99 % occupied IoU, i.e. swapping blocks through 2-bit files
lost practically nothing on this sequence.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/NKU-MobFly-Robotics__RipNeon.git
cd NKU-MobFly-Robotics__RipNeon
docker/fetch_data.sh <data>            # kitti_04.zip (402 MB) from the authors' Google Drive -> <data>/kitti_04.bag
docker build -t osrr/nku-mobfly-robotics__ripneon:demo .
docker run --rm -v <data>:/data:ro osrr/nku-mobfly-robotics__ripneon:demo
# keep outputs / real-time playback:
docker run --rm -e RATE=1.0 -v <data>:/data:ro -v <out>:/out -e RIPNEON_OUT=/out \
    osrr/nku-mobfly-robotics__ripneon:demo
```

`<out>` must be writable by uid 1000. Our runs added `--cpus=3` (timings above are on 3 CPUs).

## Limitations / notes

- No paper numbers compared: the ICRA 2026 paper is not on arXiv and its text could not be obtained; the pass
  criterion checks the method's design claims (bounded memory, lossless block swapping, real-time update) on the
  authors' data, not a table. No baselines (OctoMap, UFOMap, Voxblox, ...) were run.
- Only KITTI 04 (the smallest bag, 271 scans; trajectory length not measured) was run; KITTI 01/07/09 and skateboarding were not.
- The "map memory" is the node's own accounting (`GetMemory`: block pointers, voxel arrays, index vectors). The
  process peak RSS is much larger (791 MiB / 1086 MiB). Is most of it the message_filters queues (size 10000) of
  point clouds and PCL buffers rather than the map? Not confirmed.
- `t_r_num` ("t reload") counts local-set shifts in `ResetLocalMap`, not disk reads; swapping was shown from the
  block files' modification times instead (written >2 s before the final `SaveAll`).
- The map memory is constant from the first scan (the full local set is allocated), so "bounded" here means fixed
  by `LocalBlockNum*`, as designed.
- Timing depends on hardware: 3 CPUs here; the node uses 8 read/write threads as configured upstream.
- `ROS_DOMAIN_ID` does not apply (ROS 1); each container runs its own roscore.
- Outputs of the three runs (node logs, statistics, saved maps) were kept locally and are not part of this
  repository; the unpacked bag is 588 MB.

## Reviewer note (2026-12-21)

Checked: the logs of runs 1-3 print 271/271 scans for both block sizes, update mean 33.9 / 34.0 / 33.8 ms (small run), map memory max 56.0 MiB (bound 77.2 MiB) vs 209.5 MiB for 33x33x5, agreement 100.00 % of 7,261,216 voxels known in both (occupied IoU 99.99 %), and `RESULT: PASS`. Run 1 still has the five original checks (with the `t_r_num` check worded "swapped out and reloaded"); runs 2 and 3 add the stricter disk-write check, as the log states. The KITTI 04 bag is the authors' own redistribution on Google Drive (no login).

The result stays `partial`: the paper text was not available, so no paper numbers were compared and no baselines (e.g. OctoMap) were run; the checks are the agent's own, testing the method's design claims on one of the five sequences. The "map memory" is the node's own accounting; process peak RSS was much higher (about 0.8–1.1 GB), for reasons not established.
