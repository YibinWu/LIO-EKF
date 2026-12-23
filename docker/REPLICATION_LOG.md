---
venue: ICRA
year: 2024
repo: YibinWu__LIO-EKF
url: https://github.com/YibinWu/LIO-EKF
commit: 5a76a92
paper: "LIO-EKF: High Frequency LiDAR-Inertial Odometry using Extended Kalman Filters"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/fetch_data.py, docker/run_demo.sh, docker/evaluate.py, docker/headless.launch, docker/timing.patch
base_image: ros:noetic-ros-core-focal
gpu_required: "no"
data: "downloaded M2DGR street_08: all LiDAR and IMU messages of the complete 492 s sequence (5.4 GB, taken by HTTP ranges from the 31.2 GB bag) and its ground truth"
demo: "lio_ekf_node with the authors' m2dgr.yaml on the complete street_08 sequence at 1x, scored against the ground truth with the KITTI and ATE metrics of KISS-ICP"
run_command: docker build -t osrr/yibinwu__lio-ekf:demo . && python3 docker/fetch_data.py <data> && docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out osrr/yibinwu__lio-ekf:demo
result: success
result_detail: "m2dgr street_08, 2 identical runs: rel. 1.34 % / 1.96 deg/100m, ATE 2.22 m / 1.87 deg (paper Table I: 1.28 / 1.85 / 2.22 / 1.88); correction step 16.3-24.4 ms per scan on a shared i7-7700T (paper 13.65 ms on an i7-10700); 1 of the paper's 12 sequences run. Same scores on a second computer. Upstream HEAD a71c6b0 (deskew fix of December 2026), 2 identical runs: 1.20 / 1.69 / 1.80 / 1.63"
fixes: "CMake 3.24 from pip (SOURCE_SUBDIR needs 3.18); Eigen 3.4 from source; libtbb-dev, which the small base image lacks (ros-noetic-desktop includes it); headless launch; stop the node with rosnode kill; fetch only the two topics used, from the first link of the dataset authors"
image_size: 2.52 GB
build_minutes: 2
work_minutes: 160
date: "2026-12-23"
---

## Summary

LIO-EKF is a LiDAR-inertial odometry node for ROS 1. It predicts with every IMU message and corrects once per LiDAR scan, with a classical EKF and an adaptive point-to-point registration.

The node builds on Noetic without changes to the method, once CMake 3.18 or newer, Eigen 3.4 and TBB are installed. It ran on the complete `street_08` sequence of M2DGR, one of the sequences with its own row in Table I of the paper. All four errors are within 6 % of the paper's, and both absolute errors agree to 0.01. Two runs gave byte-identical trajectories.

Upstream fixed the LiDAR deskewing in December 2026, after the replicated commit. With this fix (HEAD a71c6b0) all four errors on the same sequence are lower: 1.20 % / 1.69 deg/100m / 1.80 m / 1.63 deg. See the reviewer note.

The run time per scan was measured on a machine shared with other jobs, so it is only indicative: 16.3-16.7 ms (24.4 ms in a third run under more load), against 13.65 ms in the paper on a faster CPU.

## Repository

- `src/OdometryServer.cpp`: parameters, queues, synchronisation of IMU and LiDAR, output files and topics. `src/lio_ekf.cpp`: the filter. `src/imuPropagation.cpp`: INS mechanisation. `src/unscendent_transform.hpp`: adaptive threshold.
- KISS-ICP v0.2.10 is downloaded by CMake (`kiss-icp.cmake`) for the voxel map, down-sampling and deskewing.
- `config/` has one file per dataset (urbanNav, m2dgr, newerCollege, and ntu_viral, which is not in the paper). `launch/` has one file per sequence, with the author's local bag paths as defaults.
- No Docker files, data, ground truth, evaluation script or run-time measurement upstream.

## Steps

1. **Target and data.** The public sequences of the paper and their sizes:

   | dataset | shortest useful sequence | full bag | LiDAR + IMU only | access |
   |---|---|---|---|---|
   | urbanNav | 20210517 | 35.2 GB | about 10.7 GB (estimated from the bag index) | Dropbox, open |
   | newerCollege | short exp | 98.5 GB (10 bags) | 18.9 GB (raw format) | Hugging Face, open |
   | m2dgr | street_08 | 31.2 GB | **5.4 GB** | see below |

   I chose `street_08`: complete, individually reported, and under the 10 GB download limit.
   - The OneDrive links in the current M2DGR README answered `403 ... The request is blocked` to curl. The first links of the same authors, in older revisions of that README (SJTU SharePoint), still work.
   - `docker/fetch_data.py` reads the index of the remote bag and downloads only `/velodyne_points` and `/handsfree/imu`, the two topics in `config/m2dgr.yaml`. The message records are copied unchanged. The sequence is not shortened: 4911 of 4911 scans and 70934 of 70934 IMU messages, equal to the counts in the index of the original bag; the largest gap between stamps is 0.11 s (LiDAR) and 0.03 s (IMU).
   - The server answered HTTP 503 seven times; the script waits and retries. The download took about 22 minutes.
2. **Pass criterion, written before the first build and run.** Every run: at least 95 % of the scans have a pose, and each of the four errors of Table I is at most 1.25 times the paper's (1.60 %, 2.31 deg/100 m, 2.78 m, 2.35 deg). Metrics: `sequence_error` and `absolute_trajectory_error` of KISS-ICP 0.2.10 (the paper cites KITTI and KISS-ICP). Run time is reported but not part of the criterion. It was not changed.
3. **Ground truth.** `GT/street_08.txt` gives ECEF positions with an orientation that is not ECEF. Before the run I compared its yaw with the direction of motion: it is east-north-up with x forward (median difference 1.5 deg). `docker/evaluate.py` converts the positions to that frame, with the origin at the first scored pose, and interpolates the 100 Hz ground truth at the scan times. With the ground truth itself as the estimate it returns zeros; with a 2 % scale error it returns 0.91 % and 0.77 m.
4. **Build.** Three failures with our small base image on Ubuntu 20.04, the system the README names:
   - `Target "lio_ekf_node" links to target "kiss_icp::core" but the target was not found`. `kiss-icp.cmake` uses `SOURCE_SUBDIR` with `FetchContent_MakeAvailable`, which CMake 3.16 ignores. Fixed with CMake 3.24.3 from pip (3.18.4 is enough). The same error is in the closed issue #4 of the repository.
   - `/usr/include/c++/9/pstl/parallel_backend_tbb.h:70:10: error: 'tbb::task' has not been declared`. Without a system TBB, KISS-ICP builds oneTBB, which `<execution>` of GCC 9 does not support. Fixed with `libtbb-dev` (TBB 2020). This comes only from our small base image: `ros-noetic-desktop` and `ros-noetic-desktop-full` both install `libtbb-dev`.
   - Eigen 3.4 is a stated prerequisite, but apt has 3.3.7: installed from source.
5. **Run time.** The repository does not measure it. `docker/timing.patch`, applied only to the copy in the image, adds a timer around `LIOEKF::lidarUpdate` (scan preprocessing, association, pose update and map update). It changes no computation: a build without the patch gives the same `odo_tum.txt` (same MD5 sum).
6. **Run 1** (11:15, 2.5 CPUs). The bag played in 8.2 minutes and the outputs were complete at 11:23:44: the last correction is at scan 4910 of 4911, and the last scan has no later IMU message to trigger it. The demo script then **hung**. The node had stopped, but `roslaunch` kept `roscore` alive and the script waited for it, until I stopped the container by hand at 13:13. Fixed with `required="true"` in `docker/headless.launch` and a time limit in `docker/run_demo.sh`. I scored the output files of this run afterwards, with the same evaluator.
7. **Run 2** (13:15, 2 CPUs, final image). The whole demo ran unattended in 8.4 minutes and ended with exit code 0.

**Time:** 160 minutes of clock time, of which 109 were the hang after run 1, with no work done. Active time is about 51 minutes, including the download.

## Result

Run 2, complete output of the evaluation:

```
[demo] load average at end: 10.18 7.71 4.23
[demo] scans with a pose: 4909/4911 (100.0 %), 4909 scored, 491.8 s, 323 m
[demo] rel. translation [%]         1.34   paper 1.28   limit 1.60
[demo] rel. rotation [deg/100m]     1.96   paper 1.85   limit 2.31
[demo] ATE translation [m]          2.22   paper 2.22   limit 2.78
[demo] ATE rotation [deg]           1.87   paper 1.88   limit 2.35
[demo] extra: position APE RMSE (evo_ape -a) 0.36 m
[demo] extra: with the IMU -> antenna offset 1.34 / 1.96 / 2.25 / 1.88
[demo] correction step per scan: mean 16.32 ms, median 13.56, 95 % 31.65, max 65.51 (paper: 13.65 ms on an i7-10700, not part of the result)
[demo] RESULT: PASS
```

| m2dgr street 08 | paper (Table I) | run 1 | run 2 |
|---|---|---|---|
| relative translation (%) | 1.28 | 1.34 | 1.34 |
| relative rotation (deg/100 m) | 1.85 | 1.96 | 1.96 |
| ATE translation (m) | 2.22 | 2.22 | 2.22 |
| ATE rotation (deg) | 1.88 | 1.87 | 1.87 |

The two `odo_tum.txt` files have the same MD5 sum. A third run during review (13:25, same image) gave the same file and scores.

| correction step per scan | mean | median | 95 % | load average, start / end | CPU limit |
|---|---|---|---|---|---|
| paper, Table II, m2dgr average, i7-10700 | 13.65 ms | - | - | - | - |
| run 1, i7-7700T | 16.69 ms | 14.23 ms | 28.35 ms | 2.35 / 1.89 | 2.5 |
| run 2, i7-7700T | 16.32 ms | 13.56 ms | 31.65 ms | 3.17 / 10.18 | 2 |
| run 3 (review), i7-7700T | 24.41 ms | 22.97 ms | 41.16 ms | 5.31 / 7.69 | 2 |

All runs were disturbed by other jobs on an older 4-core CPU, run 3 the most. Even so, the mean is at least 4 times shorter than the 100 ms between scans, so the method kept up with real time. The paper's claim of close to 100 Hz would need 10 ms; its own m2dgr figure is 73 Hz.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/YibinWu__LIO-EKF.git
cd YibinWu__LIO-EKF
docker build -t osrr/yibinwu__lio-ekf:demo .
python3 docker/fetch_data.py <data>       # 5.4 GB received; needs about 11 GB of disk while it runs; can be resumed
mkdir -p <out>
docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out osrr/yibinwu__lio-ekf:demo
```

`<data>` and `<out>` are absolute paths. The run takes about 9 minutes. `<out>` gets `odo_tum.txt`, `odo.txt`, `correction_ms.txt` and `result.txt`.

## Limitations / notes

- Only `street_08` was run. The other M2DGR sequences, urbanNav, newerCollege, the ablations (Tables III and IV) and the baselines FAST-LIO2 and LIO-SAM were not.
- **Reading the ATE.** The KISS-ICP function rotates each position error about the origin of the frame, so its translation error also contains the rotation error times the distance to the origin. The usual position error after alignment (`evo_ape -a`) is much smaller here, 0.36 m. The paper cites KISS-ICP for the ATE, and the author confirms in issue #2 of the repository that the KISS-ICP code was used.
- The paper's table notes give the relative rotation in deg/m; the values only make sense per 100 m, as in KISS-ICP.
- `street_08` is short for the KITTI metric (323 m, so segments of 100 to 300 m only).
- The offset between IMU and GNSS antenna (0.17 m forward, 0.91 m up) is ignored in the main numbers; it changes them by at most 0.03.
- The node has its own SIGINT handler, which does not end its loop (`src/OdometryServer.cpp:196`). With `roslaunch`, as in the README, Ctrl-C still ends it: roslaunch sends SIGTERM after 15 s. No output is lost, because every pose is written and flushed at once.
- `fetch_data.py` was corrected twice: a connection record can follow a message inside a chunk, and a connection cut during a download (`IncompleteRead`) was not retried. The second fault stopped the download on the second computer; the corrected script resumed it and finished.
- An undisturbed timing run was not made.

## Reviewer note (2026-12-23)

Second check on another computer (16 threads, shared with other jobs), with the data downloaded again. All counts are complete: 4911 scans and 70934 IMU messages.

Upstream merged a fix of the LiDAR deskewing on 2026-12-15 (issue #10, pull request #11). Before it, the motion of one IMU interval was used instead of the motion of one scan, so the scans were almost not deskewed. The code was therefore run at both commits, with the same configuration and criterion:

| street_08 | rel. tra. (%) | rel. rot. (deg/100 m) | ATE tra. (m) | ATE rot. (deg) | aligned position RMSE (m) |
|---|---|---|---|---|---|
| paper, Table I | 1.28 | 1.85 | 2.22 | 1.88 | - |
| 5a76a92 (replicated commit), 1x | 1.34 | 1.96 | 2.22 | 1.87 | 0.36 |
| a71c6b0 (HEAD), 1x, two runs with the same MD5 sum | 1.20 | 1.69 | 1.80 | 1.63 | 0.30 |
| HEAD without `docker/timing.patch`, 3x | 1.20 | 1.69 | 1.80 | 1.63 | 0.30 |
| HEAD with `deskew: false`, 3x | 1.38 | 2.05 | 2.30 | 1.93 | 0.38 |
| HEAD, threshold from the scan-to-scan motion (test), 3x | 1.20 | 1.69 | 1.81 | 1.63 | 0.30 |
| HEAD, points moved to the end of the scan (test), 3x | 1.11 | 1.62 | 1.85 | 1.62 | 0.19 |

- All runs have a pose for 4909 of 4911 scans and pass. The scores of 5a76a92 are the same as on the first computer.
- The run without the timer, at 3x, has the same MD5 sum as the 1x runs. So neither the timer nor the playback rate changes the estimate.
- The two rows marked "test" use changed code that is not in the image. In the last one, the deskewed points are moved by half of the scan motion: `DeSkewScan` of KISS-ICP 0.2.10 gives the points in the frame of the middle of the scan, while the header stamp of M2DGR (point times from -0.1 s to 0) and the pose of the filter are at its end. Three of the four errors and the aligned error get lower or stay the same, the ATE translation is a little higher. This is one sequence only.
- Correction step per scan at 1x: mean 14.5 and 14.0 ms (HEAD) and 12.9 ms (5a76a92), load average 10 to 15. Only indicative.
- Table I was checked on the page image of the paper: 1.28 / 1.85 / 2.22 / 1.88 is the row LIO-EKF of m2dgr street_08.
- Each dependency was removed alone, with HEAD. CMake 3.16.3: `kiss_icp::core` not found; 3.18.4 builds. Without `libtbb-dev`: `'tbb::task' has not been declared`. Eigen 3.3.7: `VectorwiseOp ... has no member named 'begin'`. On Ubuntu 22.04 (CMake 3.22, Eigen 3.4, GCC 11, and the ROS 1 packages of Ubuntu itself) the code compiles with no extra step; it was not run there.
- Corrected in this log: TBB is not a missing prerequisite of the README, the node does stop with Ctrl-C under roslaunch, and the ATE definition is confirmed by the author.
- M2DGR has an MIT licence, and its README says that it is provided for academic purposes. No data of it are in this repository; `fetch_data.py` downloads them from the links of its authors.
