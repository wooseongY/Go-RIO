---
venue: ICRA
year: 2025
repo: wooseongY__Go-RIO
url: https://github.com/wooseongY/Go-RIO
commit: ed459ee
paper: "Ground-Optimized 4D Radar-Inertial Odometry via Continuous Velocity Integration using Gaussian Process"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: Dockerfile works
replication_files: docker/Dockerfile.demo, docker/fetch_data.sh, docker/patches/no_underground_removal.patch, docker/demo/ (run_demo.sh, run_demo.py, make_launch.py, make_gt.py, evaluate.py)
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: "downloaded: NTU4DRadLM cp (3.7 GB) and MSC-RAD4R URBAN_A0 (9.6 GB) with ground truth, public Google Drive folders of the dataset authors"
demo: plays both recordings through the three nodelets as released, without the GP preintegration and without the ground filter, and compares the ATE with Tables I and III of the paper (evo)
run_command: docker build -t go-rio:upstream docker && docker build -f docker/Dockerfile.demo --build-arg BASE=go-rio:upstream -t osrr/wooseongy__go-rio:demo . && docker run --rm -v <data>:/data:ro osrr/wooseongy__go-rio:demo
result: partial
result_detail: "2 of 12 sequences, median ATE of 3 runs (paper): cp 0.671 m (0.699), URBAN_A0 2.321 m (1.757; the authors' launch file says 2.627 for the released code); without the GP integration 2.538 and 14.397 m, without the ground filter 0.789 and 3.374 m, so both claims hold on both sequences; no frame lost except in one cp run, where ROS unloaded the nodelets halfway because a heartbeat was more than 4 s late (reason of the delay not known), so check A of the criterion fixed beforehand fails"
fixes: "none in the authors' code; headless launch without RViz, bag player started after the nodelets are loaded; the ground-filter ablation needs a one-line patch in a second build, because the released code has no switch"
image_size: 6.78 GB
build_minutes: 27
work_minutes: 300
date: "2026-12-24"
---

## Summary

Go-RIO runs headless on two recordings of the paper, with the authors' Dockerfile, launch files and default parameters. On the car park sequence `cp` the absolute trajectory error (ATE) is 0.67 m, the paper gives 0.70 m. On `URBAN_A0` it is 2.32 m, the paper gives 1.76 m; a comment in the authors' launch file gives 2.63 m for the released code. Both main claims hold on both sequences: the error grows without the continuous velocity integration (3.8 and 6.2 times) and without the ground filter (1.2 and 1.5 times).

The result is `partial` for three reasons. Only 2 of the 12 sequences were run. `URBAN_A0` is 1.32 times the paper's value. And one of the runs was lost in the middle, when ROS unloaded the nodelets, so check A of our criterion ("every run") is not met.

## Repository

- Three nodelets: preprocessing (ego velocity, filters, Patchwork++ ground segmentation), scan-to-keyframe odometry (APDGICP), and a g2o pose graph with the Gaussian process (GP) velocity preintegration. The code derives from 4DRadarSLAM.
- 30 commits on `main`; the tested one is the current head (September 2026, a refactoring of the first release of May 2025). The upstream `docker/Dockerfile` builds unchanged.
- Data are not in the repository. `cp` is in the public folder of 4DRadarSLAM; the link of the NTU4DRadLM dataset answers 403, so `nyl`, `loop2` and `loop3` were not available. MSC-RAD4R is public: we took `URBAN_A0`; `RURAL_A2` (31 GB) and `RURAL_B2` (33 GB) were too large, and the `LOOP` sequences were not tried.
- The authors say in issue 4 that the exact values of the paper could not be recovered after the code was refactored.

## Steps

**Pass criterion** (written on 2026-12-24 before the demo image was built and before any run; not changed)

evo, ATE = translation RMSE with SE(3) alignment on all matched poses, association within 0.01 s; estimate = the file written on the `output_aftmapped` command; bags at 1x, default launch values; median of at least 3 runs.

- A. No loss: in every run, odometry poses and frames taken by the back-end are at least 99 % of the radar frames.
- B. `cp` ≤ 1.049 m (1.5 times the paper).
- C. `URBAN_A0` ≤ 2.636 m (1.5 times the paper).
- D. On both sequences the released system is better than with `enable_preintegration:=false`.
- E. On both sequences it is better than a build that keeps the points below the ground.

PASS = all of them.

1. **Build.** Upstream image about 20 minutes, demo layer about 7 (2 jobs).
2. **Our own errors.** The first version of the demo waited for a condition that is never true (three connections on `/command`; the nodelets share one). Later the demo read a frame count from a line that two nodelets had printed at the same time, and reported 0 frames for one good run; it now reads two lines. Neither concerns the authors' code.
3. **Main runs**: 3 repeats of 3 variants on 2 sequences.
4. **One lost run.** The second `cp` run stopped about halfway. The log says `Bond broken, exiting`, and then the three nodelet loaders finish, so the nodelets were unloaded. The bond is the ROS heartbeat between a nodelet and its manager. A late heartbeat (more than 4 s) gives exactly this picture, see "Later checks"; why it was late on our shared computer is not known. The run was repeated and counts as a failure of check A. At first we suspected a data race (see Limitations); the log does not support that.
5. **Exploration** after the main runs, one run each, see below.

## Result

ATE in m. "Lost" is the run of step 4; run 2 is its repeat.

| Sequence | Variant | Run 1 | Run 2 | Run 3 | Median | Paper |
| --- | --- | --- | --- | --- | --- | --- |
| cp | as released | 0.674 | lost, then 0.671 | 0.660 | **0.671** | 0.699 |
| cp | no ground filter | 0.787 | 0.789 | 0.794 | 0.789 | 1.307 |
| cp | no GP integration | 2.538 | 2.538 | 2.538 | 2.538 | 2.029 (*) |
| URBAN_A0 | as released | 2.321 | 2.328 | 2.316 | **2.321** | 1.757 |
| URBAN_A0 | no ground filter | 3.360 | 3.437 | 3.374 | 3.374 | 2.163 |
| URBAN_A0 | no GP integration | 14.123 | 14.477 | 14.397 | 14.397 | 12.412 (*) |

(*) Not the same variant: the paper replaces the GP by discrete integration, which the released code does not have. We switch the preintegration edge off.

- A: **FAIL** (one lost run; every other run kept all 5428 or 1513 frames). B, C, D, E: ok. So the criterion as a whole fails.

Output of the documented command with the final image (one more run of each variant):

```
[demo] sequences cp URBAN_A0, playback rate 1, results in /out
[demo] cp       FULL      run 1: 5428 frames, 5428 odometry poses, 5428 in the back-end, 441 keyframes, ATE 0.660 m
[demo] cp       NO_GP     run 1: 5428 frames, 5428 odometry poses, 5428 in the back-end, 441 keyframes, ATE 2.537 m
[demo] cp       NO_FILTER run 1: 5428 frames, 5428 odometry poses, 5428 in the back-end, 440 keyframes, ATE 0.790 m
[demo] URBAN_A0 FULL      run 1: 1513 frames, 1513 odometry poses, 1513 in the back-end, 665 keyframes, ATE 2.294 m
[demo] URBAN_A0 NO_GP     run 1: 1513 frames, 1513 odometry poses, 1513 in the back-end, 666 keyframes, ATE 14.472 m
[demo] URBAN_A0 NO_FILTER run 1: 1513 frames, 1513 odometry poses, 1513 in the back-end, 665 keyframes, ATE 3.416 m
[demo] median ATE of 1 run(s) in m, SE(3) alignment, evo (paper, Tables I and III)
[demo]   cp       FULL        0.660  (0.699)  runs: 0.660
[demo]   cp       NO_GP       2.537  (2.029)  runs: 2.537
[demo]   cp       NO_FILTER   0.790  (1.307)  runs: 0.790
[demo]   URBAN_A0 FULL        2.294  (1.757)  runs: 2.294
[demo]   URBAN_A0 NO_GP      14.472  (12.412)  runs: 14.472
[demo]   URBAN_A0 NO_FILTER   3.416  (2.163)  runs: 3.416
[demo] check A no frame lost: ok
[demo] check B cp ATE <= 1.049 m: ok
[demo] check C URBAN_A0 ATE <= 2.636 m: ok
[demo] check D GP integration helps on both: ok
[demo] check E ground filter helps on both: ok
[demo] RESULT: PASS
```

This single run prints PASS. The verdict of the replication stays with the main runs, where check A failed because of the lost run.

**Other ways to measure** (as released, median or range of 3 runs)

| | cp | URBAN_A0 |
| --- | --- | --- |
| ATE, ground truth interpolated to every keyframe | 0.70 to 0.71 | 2.56 to 2.57 |
| ATE, aligned on the first pose only | 3.40 to 3.42 | not computed |
| Front end alone (`/odom`) | 2.85 | 16.8 to 17.0 |

At 0.01 s only 83 of the 441 `cp` keyframes have a matching ground-truth pose; the interpolated value shows that this does not change the picture. The paper does not state its alignment. With the first pose only, `cp` is five times the paper's value, so the paper most likely aligned on all poses. A separate script without evo gives the same ATE for run 1 (0.674 and 2.321).

Relative error on `cp` over 1 m: 0.096 m and 0.511°. The paper gives 0.085 % and 0.722°/m. The two would agree if the paper's unit were metres per metre rather than percent; not confirmed.

### Exploration (one run each, not part of the criterion)

| Variant | cp | URBAN_A0 |
| --- | --- | --- |
| Upstream launch file with its own bag player | not run | 2.235 |
| No ground filter and no GP integration (paper, with discrete integration: 2.337 / 13.433) | 1.949 | 16.246 |
| Elevation angle changed in `fast_apdgicp` and Patchwork++ | 2.069 | 4.907 |

**Elevation angle.** `fast_apdgicp_impl.hpp:214` and `patchworkpp.hpp:553` compute the elevation as `atan2(sqrt(x*x + y*y), z)`, the angle from the vertical, while the ego-velocity estimator subtracts `M_PI_2` from the same formula. As written, the elevation uncertainty lies along the ray, where the range uncertainty should be. With `- M_PI_2` added in both files the ATE gets clearly **worse** (table), although the front end alone improves on `cp` (2.85 to 2.39 m). The released parameters were probably tuned with the formula as it is. We do not propose the change.

**IMU clock of MSC-RAD4R.** The best offset between gyro and front-end yaw rate is 0.142 s; the default of the code, 0.114 s, correlates equally well (0.963 in both cases), so the default is fine.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/wooseongY__Go-RIO.git
cd wooseongY__Go-RIO
docker/fetch_data.sh <data>
docker build -t go-rio:upstream docker
docker build -f docker/Dockerfile.demo --build-arg BASE=go-rio:upstream -t osrr/wooseongy__go-rio:demo .
docker run --rm -v <data>:/data:ro osrr/wooseongy__go-rio:demo
```

About 45 minutes for one run of each variant; `-e RUNS=3` repeats them. `-e SEQUENCES=URBAN_A0 -e VARIANTS=FULL` is the shortest run, about 4 minutes; its last line then says FAIL, because the comparison is incomplete (the version in the pull request prints "not tested" instead). Mount a writable folder and set `-e OUT=<folder>` to keep trajectories and logs. Keep the bags on a fast disk.

## Limitations / notes

- 2 of 12 sequences. The baselines of Table I were not run.
- The upstream launch files start the bag player together with the nodelets, and `ntu_cp.launch` expects the file name `cp.bag`. The demo starts the player itself, once the nodelets are loaded, and leaves RViz out.
- The back-end takes at most one frame per 0.1 s of wall time, so it falls behind the bag and catches up afterwards. The demo waits for it. Asking for the trajectory as soon as the bag ends would miss the last part.
- The RTK antenna position on the vehicle is not corrected in the ground truth of `URBAN_A0`.
- **Differences between code and paper:** the height refinement of eq. (2) exists only as comments (`patchworkpp.hpp:1019-1073`); there is no discrete integration and no switch for the ground filter.
- **Two small points in the code, without a visible effect here:** `max_acceptable_angle` is given in degrees and compared with radians (as in 4DRadarSLAM); and `imu_queue.push_back` (`radar_graph_slam_nodelet.cpp:339`) does not take the lock that the readers of the queue take. Five fast replays and all other runs showed no problem from the second. Both are measured under "Later checks".
- The licence is stated in three ways: GPLv3 in `gorio/LICENSE` (as in 4DRadarSLAM, from which the code derives), BSD in `package.xml`, BSD-2-Clause in source headers.
- The main runs 2 and 3 used the demo image plus a debugger, meant to record a freeze; the SLAM build is the same. Afterwards only the reading of the frame count in `run_demo.py` changed.
- CPU only, `--cpus=3`, builds with 2 jobs, shared computer. The median times (as released, run 3) are therefore only indicative: ground segmentation 30 and 6 ms, GP 18 and 5 ms, optimisation 26 and 33 ms (`cp` and `URBAN_A0`).

## Later checks (2026-12-24 and 25, for the pull request)

One run each, after the main runs and not part of the criterion. Diagnostic lines were added only in a copy of the code.

**The lost run.** ROS unloads a nodelet when the heartbeat between it and its manager is more than 4 s late (`bond`, default setting). We tried to cause this in the first minute of `cp`:

| Disturbance | Default | With `/bond_disable_heartbeat_timeout` = true |
| --- | --- | --- |
| Manager paused for 2 s | nodelets stay | not run |
| Manager paused for 7 s | `Bond broken, exiting`, all three nodelets unloaded | nodelets stay |
| Loader of the back-end paused for 7 s | `Bond broken, exiting`, one nodelet unloaded | nodelets stay |
| Container limited to 0.3 CPU cores for 20 s | nodelets stay | nodelets stay |
| Container limited to 0.05 CPU cores for 20 s (twice with the default) | nodelets stay | nodelets stay |

So a delay of more than 4 s gives the picture of the lost run, but a lack of CPU time alone did not cause it. What delayed the heartbeat in our run is not known. It is a ROS mechanism and nothing points to the authors' code. The same parameter as a line in the launch file also works (manager paused for 7 s, nodelets stay). The demo of the pull request switches this timeout off (`-e BOND_TIMEOUT=1` keeps it); the runs above were made with the default.

**Settings**, ATE in m (as released, all runs of these two days: 0.660 to 0.678 and 2.294 to 2.328):

| Variant | cp | URBAN_A0 |
| --- | --- | --- |
| `patchwork_erase_all_underground:=false`, which the comments in the code describe as the behaviour of the version used for the paper | 0.739 | 3.411 |
| `max_acceptable_angle` applied in degrees (3 and 2 degrees, given in radians) | 0.692 | 2.517 |

Neither explains the difference to the paper on `URBAN_A0`.

**`max_acceptable_angle`.** The launch files say "degree", and `scan_matching_odometry_nodelet.cpp:607` compares the value with an angle in radians. The same lines are in 4DRadarSLAM. The largest angle in the two diagnostic runs was 31.1 degrees (`cp`) and 36.7 degrees (`URBAN_A0`), so a limit of 3 or 2 rad never acted: the 4 to 6 rejected frames per run (none without the ground filter) were rejected by their translation. In degrees, the limit would also have rejected 1 of 5410 and 19 of 1512 other frames. When it is applied, 6 and 27 frames are rejected, the front end alone gets better on `cp` (2.85 to 1.55 m) and worse on `URBAN_A0` (16.8 to 32.4 m), and the final ATE does not improve (table). So we do not propose to change the behaviour.

**`imu_queue`.** The IMU callback of the back-end and the timer that reads the queue run in different threads (`getNodeHandle` and `getMTNodeHandle`). We counted how often the reader held the lock at the moment of a `push_back`, which does not ask for it: 25 of 90000 on `cp` and 2 of 20000 on `URBAN_A0`. So the simultaneous access does happen. We have not seen a failure from it. With the lock added, the demo gives 0.667 and 2.305 m, the same as before.

**Demo of the pull request**, built from a fresh clone; with both recordings, default settings:

```
[demo] sequences cp URBAN_A0, playback rate 1, results in a temporary folder
[demo] cp       FULL      run 1: 5428 frames, 5428 odometry poses, 5428 in the back-end, 441 keyframes, ATE 0.678 m
[demo] URBAN_A0 FULL      run 1: 1513 frames, 1513 odometry poses, 1513 in the back-end, 666 keyframes, ATE 2.312 m

[demo] median ATE of 1 run(s) in m, SE(3) alignment, evo (paper, Tables I and III)
[demo]   cp       FULL        0.678  (0.699)  runs: 0.678
[demo]   URBAN_A0 FULL        2.312  (1.757)  runs: 2.312

[demo] criterion A no frame lost: ok
[demo] criterion B cp ATE <= 1.049 m: ok
[demo] criterion C URBAN_A0 ATE <= 2.636 m: ok
[demo] criterion D GP integration helps on both sequences: not tested in this run
[demo] criterion E ground filter helps on both sequences: not tested in this run
[demo] exit code 0; 0 means that every run gave a trajectory and no tested criterion of B to E failed
```

It runs only the released configuration by default, prints each criterion with the same limits, and says "not tested" where a run has no data for it. The exit code covers the parts that work (criteria B to E as far as tested); `-e STRICT=1` asks for all five.

## Reviewer note (2026-12-24)

- The ATE of all 18 main runs and of the 6 runs of the final image was computed again with a separate script (nearest time stamp within 0.01 s, SE(3) alignment): same values as in the tables.
- The paper values were read in Tables I and III; the comment with 2.627 in `msc_urban.launch` and the authors' answer in issue 4 were read too.
- Only 152 of 666 (`URBAN_A0`) and 83 of 441 (`cp`) key frames have a ground-truth pose within 0.01 s; with interpolated ground truth the errors are 2.56 and 0.70 m.
- `partial`: 2 of 12 sequences, one lost run (check A failed), and `URBAN_A0` is 32 % above the paper.
