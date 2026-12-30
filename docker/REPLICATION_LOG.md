---
venue: ICRA
year: 2025
repo: PRBonn__kinematic-icp
url: https://github.com/PRBonn/kinematic-icp
commit: d5b513e
paper: "Kinematic-ICP: Enhancing LiDAR Odometry with Kinematic Constraints for Wheeled Mobile Robots Moving on Planar Surfaces"
languages: C++, Python
ros: ROS 2 Jazzy
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/compare_poses.py, docker/check_timestamps/CMakeLists.txt, docker/check_timestamps/check_timestamps.cpp, docker/suggested_fixes.patch (small set; the full comparison is in the branch osrr-replication of the fork)
base_image: ros:jazzy-ros-base
gpu_required: "no"
data: downloaded (authors' sample bag, 780 MB, 122.7 s, Husky with Hesai XT32 and 2D laser, no reference pose)
demo: the authors' offline node on the sample bag (3D twice, 2D once), KISS-ICP variants, ablation of the regularisation, RPE and ATE against our own LiDAR reference
run_command: docker build -t osrr/prbonn__kinematic-icp:demo . && docker run --rm --init --user "$(id -u):$(id -g)" -v "$PWD/data:/data" -v "$PWD/results:/results" osrr/prbonn__kinematic-icp:demo
result: partial
result_detail: "Paper sequences not public; on the authors' 2-minute sample bag, against our own LiDAR reference: released node RPE 5.44 %, ATE 0.518 m (wheel odometry 4.68 %, 3.145 m), criterion FAIL (6 of 8 checks pass); with a two-line fix of the scan deskewing 3.17 %, 0.167 m; paper version v0.0.1 3.41 %, 0.192 m"
fixes: "none needed to build or run; found: the ROS node of v0.1.0 and later loses the scan deskewing with absolute point times (reference into an array that is overwritten), two-line fix in docker/suggested_fixes.patch, not applied by default"
image_size: 1.08 GB
build_minutes: 3
work_minutes: 65
date: "2026-12-30"
---

> This branch contains a small part of the replication: the image, a short run of the offline node, and a test of the point times. The sections up to the reviewer note describe the **full replication**. Its scripts (`docker/tools`, `export_bag.py`, `make_reference.py`, `evaluate.py`) are in the branch [`osrr-replication`](https://github.com/OpenSourceRoboticsRepos/PRBonn__kinematic-icp/tree/osrr-replication) of our fork. The full demo ends with `FAIL`, with and without the fix. The section "Test of this branch" describes the short demo.

## Summary

The package builds and runs without changes on ROS 2 Jazzy, but the tables of the paper cannot be reproduced: their seven sequences are not public. On the authors' 2-minute sample bag we compared the methods with a reference trajectory that we made from the same LiDAR scans. This is not ground truth.

- The current ROS node reaches 5.44 % RPE and 0.518 m ATE. This misses our criterion, so the demo prints `FAIL`.
- The cause is a fault in the ROS node: scan deskewing has no effect on this bag. With a two-line fix the node reaches 3.17 % and 0.167 m. The paper version (tag `v0.0.1`) does not have the fault and reaches 3.41 % and 0.192 m.
- The wheel odometry has 4.68 % and 3.145 m. All versions therefore remove most of the global drift, but the released node has a higher RPE than the wheel odometry.
- The paper's lower RPE compared with KISS-ICP started from wheel odometry is not confirmed on this bag, with or without the fix.

## Repository

C++ library (`cpp/`) on top of KISS-ICP v1.2.0 and a ROS 2 package (`ros/`) with an online and an offline node. There are no tests or evaluation scripts. The paper says that its version is the tag `v0.0.1`. HEAD (`d5b513e`) is newer than `v0.1.1`.

## Steps

1. **Data.** The README links one bag: 1226 scans of a Hesai XT32, 4907 scans of a 2D laser, wheel odometry (83.4 m), no GNSS, no IMU messages and no reference pose. The platform is the one of the "Campus" sequences. The file name says "clipped"; which sequence it comes from is not stated. In issue #25 the authors say that the company's data cannot be released. We found no other data in the README, issues or releases. The folder listing of the project server answers 403, so we did not look further there.
2. **Criterion**, written before the first odometry run (8 checks). For the accuracy: ATE at most 0.42 m and RPE at most 2.97 % (worst Campus values of Kinematic-ICP in Table II), both below the wheel odometry, and an RPE below the three KISS-ICP variants. Because of the missing data the result could only be `partial`.
3. **Build** at the first try, two jobs.
4. **Offline node**: two 3D runs give identical files. 1215 of 1226 poses are written (see notes).
5. **Comparison program** (`docker/tools`): it calls the authors' library directly and gave a different trajectory from the node (up to 1.7 m). We traced this to the point times in the node (next section). With the fix, the node ends 8 mm from the program.
6. **Reference**: every scan is registered with small_gicp directly to 8 anchor scans that are adjusted together, so errors do not add up. Two independent anchors give poses that differ by 0.019 m and 0.122° (median).
7. **Full demo** with the default command, 18 minutes: the same numbers as in the separate runs. Afterwards only the text of checks 6 and 7 was made clearer and the evaluation was repeated on the same files. The download step was tested with an empty data folder.

### The fault in the ROS node

`TimeStampHandler.cpp`, lines 116 and 117, keep `const double &` references to the largest and smallest point time. `std::transform` then overwrites the same array. As soon as the smallest time (the first point) becomes 0, all later points are divided by the full absolute time and get a value of almost 1. Deskewing then moves nothing.

- It affects clouds with absolute point times, as in the authors' bag. If the times start at 0 and the last point is the latest, the result is right.
- Evidence: the node with `deskew:=false` gives almost the same result as the default (5.44 %, 0.519 m).
- The code entered with the release `v0.1.0`; `v0.0.1` copies the values and is right, and so does KISS-ICP. The open pull request #32 and the branch `benedikt/31_fix_TimeStampHandler` change nearby lines but keep the references.

## Result

Metrics as in the paper (KITTI translation error, ATE after alignment), but segments of 1 to 50 m, because the path is too short for 100 m. **The reference is our own.**

| Method (sample bag) | RPE (%) | ATE (m) | Paper, Campus 0 / 1 / 2: RPE | Paper: ATE |
|---|---|---|---|---|
| Wheel odometry | 4.68 | 3.145 | 4.93 / 4.71 / 2.63 | 3.25 / 6.52 / 1.87 |
| KISS-ICP | 4.23 | 0.213 | 4.90 / 5.37 / 8.82 | 0.31 / 0.50 / 0.29 |
| Wheel odometry + 3D KISS-ICP | 2.95 | 0.207 | 4.64 / 3.82 / 5.97 | 0.34 / 0.32 / 0.31 |
| Wheel odometry + 2D KISS-ICP (our version) | 2.69 | 0.148 | 4.43 / 3.94 / 6.77 | 0.32 / 0.26 / 0.25 |
| **Kinematic-ICP, node as released (HEAD)** | **5.44** | **0.518** | 2.97 / 2.93 / 2.13 | 0.28 / 0.42 / 0.22 |
| Kinematic-ICP, node with the fix | 3.17 | 0.167 | | |
| Kinematic-ICP, paper version `v0.0.1` | 3.41 | 0.192 | | |
| Kinematic-ICP, 2D laser | 3.51 | 0.214 | not in the paper | |

These are different recordings, so the paper's columns show the size of the values only.

Ablation of the regularisation, with the authors' library and correct point times. The paper's Table III uses other sequences (Palace, Warehouse Small):

| beta | 0.01 | 0.1 | 1 | 10 | 100 | none | adaptive |
|---|---|---|---|---|---|---|---|
| RPE (%) | 3.04 | 3.31 | 3.91 | 3.98 | 3.98 | 3.98 | 3.17 |
| ATE (m) | 0.363 | 0.158 | 0.214 | 0.223 | 0.227 | 0.225 | 0.168 |

The adaptive value is close to the best fixed value in both metrics, as the paper says. Without regularisation both errors are higher.

- **Kinematic constraint**: height and tilt stay constant. The sideways part of the correction per scan is 0.0 mm (median) and 0.17 mm (99 %), against 16 mm and 132 mm for KISS-ICP in 2D with wheel odometry.
- **Speed**, one thread, container limited to 2 cores on a shared computer: 20.1 to 24.1 ms per scan (load 4 to 8), 42 to 50 Hz. The paper gives 100 Hz on one core of an unnamed CPU. In the same setting KISS-ICP needs 160 to 162 ms and the version with 3D wheel odometry 123 to 139 ms.

```
against the stand-in reference      RPE [%]  ATE [m]
Wheel odometry                         4.68    3.145
KISS-ICP                               4.23    0.213
WO + 3D KISS-ICP                       2.95    0.207
WO + 2D KISS-ICP (own version)         2.69    0.148
Kinematic-ICP (authors' node)          5.44    0.518
Kinematic-ICP (2D laser)               3.51    0.214
Kinematic-ICP library with correct scan times (docker/tools), by regularisation:
  beta 0.01                            3.04    0.363
  beta 0.1                             3.31    0.158
  beta 1                               3.91    0.214
  beta 10                              3.98    0.223
  beta 100                             3.98    0.227
  beta none                            3.98    0.225
  beta adaptive                        3.17    0.168
[demo] check 1 ok   3D mode: 1215 of 1226 scans have a pose
[demo] check 2 ok   2D mode: 4867 of 4907 scans have a pose
[demo] check 3 ok   planar motion: height change 0.0e+00 m, tilt 3.0e-08 rad
[demo] check 4 ok   two runs end 0.0e+00 m apart
[demo] check 5 ok   reference: two-anchor difference 0.019 m, 0.122 deg (median)
[demo] check 6 FAIL RPE 5.44 % (limit 2.97), ATE 0.518 m (limit 0.42); wheel odometry 4.68 %, 3.145 m
[demo] check 7 FAIL RPE 5.44 % below the best KISS-ICP variant (2.69 %)
[demo] check 8 ok   24.1 ms per 3D scan with one thread
[demo] RESULT: FAIL
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/PRBonn__kinematic-icp.git
cd PRBonn__kinematic-icp
docker build -t kinematic-icp .
mkdir -p data results
docker run --rm --init --user "$(id -u):$(id -g)" \
  -v "$PWD/data:/data" -v "$PWD/results:/results" kinematic-icp
```

The first run downloads the bag and checks its SHA-256 value. The demo takes about 20 minutes on two cores and ends with `FAIL` on checks 6 and 7. To build the node with the fix, add `--build-arg APPLY_FIXES=1`; the demo then also fails, because the RPE stays above the limit and above two KISS-ICP variants.

For the paper version, check out the tag `v0.0.1`, build it with `colcon build` in the same image, and start the offline node with `visualize:=false` and an `output_dir` that ends with `/`.

## Limitations / notes

- The reference uses the same scans as the methods, so it favours LiDAR methods over the wheel odometry in principle. Its noise of about 2 cm matters for the short segments (1 and 2 m), which dominate the RPE.
- With a smoothed reference (added after the first evaluation, not part of the criterion) the fixed node has an RPE of 2.97 %, against 3.02 % for the 2D and 3.26 % for the 3D KISS-ICP variant; the released node has 6.08 %. The order of these three is therefore not decided by this bag.
- One bag of 2 minutes on one platform. The warehouse results, where the paper shows the largest advantage, are not tested.
- WO + 2D KISS-ICP is our own implementation; the authors did not publish theirs. EKF and Fuse were not run.
- All methods use 1 m voxels, 100 m range and no minimum range, as in the configuration of this repository.
- The offline node does not process the scans of the last second (11 of 1226, 40 of 4907 in 2D): `IsMessageAvailable()` looks at the bag reader and not at its 1 s buffer.
- `fixed_regularization` in the configuration is 1/beta of the paper.
- The README gives the name of the output file as `<ROSBAG>_kinematic_poses_tum.txt`; it is `<ROSBAG>_kinematic_icp_poses_tum.txt`.
- All containers ran with `--cpus=2 --memory=24g`, builds with 2 jobs, CPU only.

## Reviewer note (2026-12-30)

- Computed the errors against the stand-in reference again with a separate script (starts at every scan, own alignment): released node RPE 5.46 %, ATE 0.518 m; with
  deskewing switched off 5.46 %, 0.519 m; with the fix 3.13 %, 0.167 m; `v0.0.1` 3.31 %, 0.192 m; wheel odometry 4.68 %, 3.145 m; the KISS-ICP variants 4.14, 2.85 and 2.64 %.
  The ATE values are equal to those above and the RPE values differ by at most 0.1 points (other choice of the segment ends).
- Read the fault in `TimeStampHandler.cpp`: the minimum and maximum are references to elements of the vector that `std::transform` overwrites. After the first element becomes 0,
  the others are divided by nearly their own absolute time, so all are close to 1. That the run without deskewing gives the same error confirms the effect.
- The reference is our own and is made from the same scans. It is good enough to show the effect of the fault, but not to rank methods that differ by some tenths of a point.
- The result stays `partial`: the sequences of the paper are not public, and checks 6 and 7 of the criterion fail, also with the fix.

## Test of this branch

2026-12-30, on the current `main` (`d5b513e`), CPU only, `--cpus=2 --memory=24g`, build with 2 jobs.

The short demo runs the offline node on the sample bag (3D, 2D, and 3D without deskewing) and tests `TimeStampHandler::ProcessTimestamps()`. It has three checks: poses in 3D mode, poses in 2D mode, and right point times for the 3D clouds. **It does not test the accuracy.** The accuracy criterion of the full replication (checks 6 and 7 above) is not changed and is still not met, also with the fix, because the RPE of 3.17 % is above the limit of 2.97 % and above two of the three KISS-ICP variants.

| | As released | `APPLY_FIXES=1` |
|---|---|---|
| Poses, 3D (1226 scans) | 1215 | 1226 |
| Poses, 2D (4907 scans) | 4867 | 4907 |
| 3D clouds with wrong point times | 1226 of 1226 | 0 of 1226 |
| 2D scans with wrong point times | 0 of 4907 | 0 of 4907 |
| Largest distance between the paths with `deskew` true and false | 0.014 m | 1.682 m |
| Result of the short demo | FAIL (third check) | PASS |
| Time | about 1 minute | about 1 minute |

`docker/suggested_fixes.patch` here has two parts: the two lines in `TimeStampHandler.cpp`, and two lines in `RosbagUtils.cpp` that let the offline node process the scans that are still in its buffer at the end of the bag. The second part only adds poses at the end; the poses before are identical.

Accuracy of these runs, computed with `evaluate.py` of the full replication against our own reference (first 1215 scans):

| | RPE (%) | ATE (m) |
|---|---|---|
| Node as released | 5.44 | 0.518 |
| Node as released, `deskew: false` | 5.44 | 0.519 |
| Node with the patch | 3.17 | 0.167 |
| `v0.0.1`, built again | 3.41 | 0.192 |

Test of the function with made-up clouds (share of points with an error above 0.1 % of the scan duration):

| Point times | As released | With the patch |
|---|---|---|
| Absolute, float64 seconds, in order of time | 99.8 % | 0 |
| Absolute, float64 nanoseconds, in order of time | 99.9 % | 0 |
| Absolute, latest point first | 99.9 % | 0 |
| Absolute, ring by ring | 93.7 % | 0 |
| From 0, float32 seconds, in order of time | 0 | 0 |
| From 0, uint32 nanoseconds, in order of time | 0 | 0 |
| From 0, float32 seconds, ring by ring, latest point not in the last ring | 93.6 % | 0 |
| From 0.005 s, float32 seconds, in order of time | 97.9 % (error at most 5 % of the scan) | 0 |

- The function is right when the first point has the time 0 and no earlier point follows the latest one. This is the case for all 2D scans of the bag, because `laser_geometry` gives times relative to the start of the scan. The 2D result does therefore not change with the patch.
- The open pull request #32 (`2a71061`) gives the same wrong times in this test. It solves another problem (equal or missing times).
- Not tested: the online node, other ROS versions, and other sensors than the two in the bag.
