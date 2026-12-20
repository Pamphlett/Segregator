---
venue: ICRA
year: 2023
repo: Pamphlett__Segregator
url: https://github.com/Pamphlett/Segregator
commit: d56f013
paper: "Segregator: Global Point Cloud Registration with Semantic and Geometric Cues"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/entrypoint.sh, docker/segregator_headless.launch, docker/run_demo.bash, docker/eval_pose.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: bundled (4 KITTI 00 velodyne scans + labels in materials/); downloaded KITTI 00 GT poses and calib from public GitHub copies (<0.5 MB)
demo: 12 headless registrations of the bundled KITTI 00 pairs 0->20, 0->30, 0->4413 (default and G-TRIM pruning, yaw perturbations, label deterioration), checked against KITTI GT with the paper's 2 m / 5 deg success test
run_command: docker build -t osrr/pamphlett__segregator:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void --cpus=3 osrr/pamphlett__segregator:demo
result: partial
result_detail: "12/12 bundled-pair registrations succeed by the paper's test (raw KITTI GT: 1.24-1.82 m, 1.22-1.97 deg; vs ICP-refined GT 0.08-0.29 m, 0.17-1.61 deg; ~0.5 s each), identical in 2 runs; shipped USE_CERT: true gives 26.6 m / 179.5 deg and a certifier that did not finish in 12 min; Table II (83,989 pairs) needs KITTI, not run"
fixes: snapshots.ros.org 403 -> packages.ros.org with current key; add libgoogle-glog-dev (registration.h includes glog); pin PMC to 16af470 (2022-10); in-image patch of the example for param-driven scan names and exit after solving; headless launch with type=str names; USE_CERT=false in the demo
image_size: 4.09 GB
build_minutes: 2
work_minutes: 30
date: "2026-12-20"
---

## Summary

Segregator is a global LiDAR registration method that builds correspondences from semantic clusters
(car, trunk centroids, all-to-all) and FPFH features on building/vegetation points, then prunes them
with a TEASER++-style maximum clique (optionally G-TRIM). The catkin package builds in a ROS Noetic
image after two small fixes (dead ROS apt snapshot, missing glog headers). A headless demo runs the
authors' example on the four KITTI 00 scans bundled in `materials/` and evaluates the estimate against
the KITTI 00 ground truth, which was downloaded from public GitHub copies (no KITTI account).
All 12 registrations pass the paper's success test (< 2 m and < 5 deg), including all yaw
perturbations and 90 % label deterioration, in about 0.5 s each on 3 CPUs.

The result is **partial**: only three bundled pairs of one sequence could be tested (the paper's
Table II benchmark needs the full KITTI odometry and SemanticKITTI data), the errors against the raw
KITTI poses (1.2-1.8 m) are much larger than the paper's APE of 0.09 m on seq. 06 (although the
raw poses themselves miss an ICP alignment of the scans by about the same amount in our check, see Result), and the
pre-registered criterion was changed after the first run (USE_CERT, below).

## Repository

- C++17 ROS 1 catkin package; single executable `segregator_example`
  (`examples/segregator_example.cpp`), TEASER++ sources copied in `src/` and `include/teaser/`,
  PMC and Spectra fetched by CMake ExternalProject.
- `materials/`: KITTI 00 scans 000000, 000020, 000030, 004413 (`.bin`) with SemanticKITTI-format
  `.label` files (whether these are ground-truth labels or SPVNAS predictions is not stated), and the
  pair lists of Table II (`kitti{00,05,06,07,08}_{3to5,8to10,10to15}.txt`, 83,989 lines in total,
  matching the paper's pair count).
- The example hard-codes the pair 000000 -> 000030 (`segregator_example.cpp`, `src_path`/`tgt_path`),
  although the README says frames 0 and 4413; `src_indx`/`tgt_indx` in the YAML are read but unused.
  After solving it publishes for RViz forever.
- No Dockerfile upstream; no neural network code (labels are inputs).

## Steps

Paper: arXiv 2301.07425. Targets: Table II (success rate on
KITTI loop pairs; success = e_trans < 2 m and e_rot < 5 deg, Sec. IV-B), Fig. 3/Table I (robustness to
yaw perturbation and label deterioration, KITTI 05 frames 1/10), Table IV (APE 0.09 m / 0.27 deg on
KITTI 06 successful pairs, 0.10 s). Only the bundled KITTI 00 scans are available without a KITTI
account, so Table II/IV cannot be reproduced; the closest test is the paper's success criterion on the
bundled pairs.

Pass criterion (written before the first run): every one of the 12 runs of `docker/run_demo.bash`
(bundled KITTI 00 pairs 0->20, 0->30, 0->4413 with the shipped parameters and with G-TRIM;
0->30 with yaw perturbations 0.25/0.5/0.75/1.0 pi; 0->30 with 50 % and 90 % label deterioration)
must be within 2 m and 5 deg of the KITTI 00 ground-truth relative pose (the paper's success
criterion, Sec. IV-B). Any run outside -> FAIL.

Ground truth: KITTI 00 poses from evo's test data (`KITTI_00_gt.txt`, 4541 poses = Table III; line 2
identical to the KITTI devkit file) and the seq. 00 `calib.txt` from MDGAT-matcher (its `Tr` line
identical to a second public copy in pc-nerf). T_gt(src->tgt, velodyne) = Tr^-1 P_tgt^-1 P_src Tr;
errors as in the paper: dT = T_est T_gt^-1, e_trans = |dt|, e_rot = arccos((tr dR - 1)/2). Pair
distances from the GT: 0->20 17.3 m, 0->30 26.6 m (both beyond the paper's "hard" 10-15 m range),
0->4413 11.3 m (hard, a loop closure with 62 deg yaw).

1. Dockerfile on `ros:noetic-perception-focal` (all ROS dependencies already in the image).
   First build: `E: Failed to fetch http://snapshots.ros.org/noetic/final/ubuntu/dists/focal/InRelease 403 Forbidden`
   -> replaced by `packages.ros.org` with the current `ros.key` (needed for `python3-catkin-tools`).
2. Second build: `include/teaser/registration.h:24:10: fatal error: glog/logging.h: No such file or directory`
   -> `libgoogle-glog-dev` (only the header is needed; no glog calls).
3. PMC is cloned from `master` (updated in 2025); pinned to 16af470 (2022-10-02), the last commit
   before the paper, by a `sed` on the in-image copy of `cmake/pmc.CMakeLists.txt.in`. Spectra was
   already pinned. `catkin build -j3 -p1` took 37-41 s; whole image build about 1-2 min.
4. Made the example usable headless without touching the repository: a `sed` in the Dockerfile edits
   the in-image copy so the scan folder/names come from ROS params (`/data_dir`, `/src_name`,
   `/tgt_name`, defaults = the upstream hard-coded 000000/000030), prints the solution with 10 digits,
   and the publishing loop runs only while `/keep_publishing` is true (default true, so
   `run_segregator.launch` behaves as upstream). `docker/segregator_headless.launch` sets
   `keep_publishing:=false` and `required="true"`.
5. First demo run (see the run logs): the names were passed as `<param value="000020">`, which ROS
   parses as an integer, so the node fell back to 000030 (fixed with `type="str"`). That run (0->30,
   shipped parameters incl. `USE_CERT: true`) printed
   `solution is: -0.999 0.016 -0.041 0.0405 / ...` = **26.555 m, 179.538 deg** from the GT, and then the
   DRS certifier used 12 min 43 s of CPU without finishing; I stopped the container.
   Possibly related (`examples/segregator_example.cpp`, the `if (USE_CERT)` blocks at lines 333, 359,
   387 and 413): with `USE_CERT` the car and trunk centroids are divided by the scan extent
   (`Max Diff is: 159.366`), while `noise_level` stays 0.2 (`config/segregator_params.yaml:69`, used as
   the noise bound at line 538, i.e. ~32 m in metric units) and the solution printed at line 554 is not
   scaled back. With `USE_CERT: false`, 0->30
   gave 1.364 m / 1.411 deg in 0.51 s.
   **Criterion revision (after this failed run):** the "shipped parameters" runs now use the shipped
   YAML with `USE_CERT=false` (`DEMO_USE_CERT=true` restores it). Everything else in the criterion is
   unchanged. Because this change came after a failure, the result cannot be better than partial.
6. Raw-GT errors were 1.2-1.8 m with ~1.5 deg in every pair, so I checked the ground truth: a
   point-to-point ICP (scipy, points 3-60 m) started from the KITTI GT converges, on all three pairs,
   to the same pose as ICP started from Segregator's estimate (difference 0.00 m / 0.00 deg), which is
   1.32/1.49/1.63 m and 1.59/1.56/1.08 deg from the raw GT (residual 0.15-0.23 m). In this check the
   raw KITTI poses did not align these scans exactly (registration benchmarks such as FCGF's refine
   KITTI GT with ICP for this reason). The cause of the offset is not confirmed. `eval_pose.py` now also prints errors against this ICP-refined
   GT, for information only; the PASS test still uses the raw GT.
7. Final demo run twice; image rebuilt to include scipy.

Build constraints: every container ran with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`;
`catkin build -j3 -p1` and `MAKEFLAGS=-j3`; details are in the run logs.

## Result

Third run (second run identical for the default-mode runs, G-TRIM differs by <= 0.02 m, OpenMP):

```
[demo] run  1 default 000000->000020 yaw=0   *pi det=0    e_trans=1.255 m  e_rot=1.496 deg  (vs ICP-refined GT: 0.143 m 0.224 deg)  cert=-  algo=0.4487s wall=2.0s  OK
[demo] run  2 default 000000->000030 yaw=0   *pi det=0    e_trans=1.364 m  e_rot=1.411 deg  (vs ICP-refined GT: 0.209 m 0.677 deg)  cert=-  algo=0.4857s wall=1.9s  OK
[demo] run  3 default 000000->004413 yaw=0   *pi det=0    e_trans=1.697 m  e_rot=1.534 deg  (vs ICP-refined GT: 0.081 m 0.584 deg)  cert=-  algo=0.7228s wall=2.4s  OK
[demo] run  4 gtrim   000000->000020 yaw=0   *pi det=0    e_trans=1.261 m  e_rot=1.489 deg  (vs ICP-refined GT: 0.141 m 0.167 deg)  cert=-  algo=0.5751s wall=2.2s  OK
[demo] run  5 gtrim   000000->000030 yaw=0   *pi det=0    e_trans=1.427 m  e_rot=1.490 deg  (vs ICP-refined GT: 0.096 m 0.777 deg)  cert=-  algo=0.5701s wall=2.1s  OK
[demo] run  6 gtrim   000000->004413 yaw=0   *pi det=0    e_trans=1.822 m  e_rot=1.969 deg  (vs ICP-refined GT: 0.245 m 1.611 deg)  cert=-  algo=0.6414s wall=2.2s  OK
[demo] run  7 default 000000->000030 yaw=0.25*pi det=0    e_trans=1.364 m  e_rot=1.410 deg  (vs ICP-refined GT: 0.209 m 0.676 deg)  cert=-  algo=0.5095s wall=2.2s  OK
[demo] run  8 default 000000->000030 yaw=0.5 *pi det=0    e_trans=1.364 m  e_rot=1.411 deg  (vs ICP-refined GT: 0.209 m 0.677 deg)  cert=-  algo=0.4414s wall=1.9s  OK
[demo] run  9 default 000000->000030 yaw=0.75*pi det=0    e_trans=1.364 m  e_rot=1.410 deg  (vs ICP-refined GT: 0.209 m 0.676 deg)  cert=-  algo=0.526s wall=2.1s  OK
[demo] run 10 default 000000->000030 yaw=1.0 *pi det=0    e_trans=1.364 m  e_rot=1.411 deg  (vs ICP-refined GT: 0.209 m 0.677 deg)  cert=-  algo=0.5135s wall=2.0s  OK
[demo] run 11 default 000000->000030 yaw=0   *pi det=0.5  e_trans=1.332 m  e_rot=1.429 deg  (vs ICP-refined GT: 0.290 m 0.971 deg)  cert=-  algo=0.4901s wall=1.9s  OK
[demo] run 12 default 000000->000030 yaw=0   *pi det=0.9  e_trans=1.446 m  e_rot=1.220 deg  (vs ICP-refined GT: 0.213 m 1.422 deg)  cert=-  algo=0.4283s wall=2.0s  OK
[demo] RESULT: PASS (12/12 registrations within 2 m / 5 deg of KITTI 00 ground truth)
```

Run 2 G-TRIM rows: 0->20 1.244 m / 1.469 deg, 0->30 1.436 / 1.356, 0->4413 1.813 / 1.973 (second run).
Shipped `USE_CERT: true` (step 5, first run): 26.555 m / 179.538 deg, certifier not done
after 12 min.

| Quantity | Paper | This replication |
| --- | --- | --- |
| Success (< 2 m, < 5 deg) | Table II, KITTI 00 hard (10-15 m): 80.7 % of 21,267 pairs | 3/3 bundled pairs (11-27 m), both pruning modes, 2 runs |
| Yaw perturbation robustness | Fig. 3: succeeds at all yaw perturbations (KITTI 05, 1->10) | 0->30: identical estimate for 0, 45, 90, 135, 180 deg |
| Label deterioration | Table I (KITTI 05): 0.04-0.31 m, 0.20-1.70 deg up to 90 % | 0->30: 50 % 1.33 m / 1.43 deg; 90 % 1.45 m / 1.22 deg (raw GT) |
| Pose error | Table IV (KITTI 06): APE 0.09 m / 0.27 deg | raw GT 1.24-1.82 m / 1.22-1.97 deg; ICP-refined GT 0.08-0.29 m / 0.17-1.61 deg |
| Time per pair | Table IV: 0.10 s | 0.43-0.72 s (3 CPUs; clustering ~0.45 s, solver 0.02-0.06 s) |

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Pamphlett__Segregator.git
cd Pamphlett__Segregator
docker build -t osrr/pamphlett__segregator:demo .
docker run --rm --cpus=3 osrr/pamphlett__segregator:demo
# keep logs and results.csv:
docker run --rm -e DEMO_OUT_DIR=/out -v <outdir>:/out osrr/pamphlett__segregator:demo
# shipped USE_CERT: true (slow, wrong pose):
docker run --rm -e DEMO_USE_CERT=true -e DEMO_TIMEOUT=900 osrr/pamphlett__segregator:demo
# one pair from your own folder of .bin + .label files:
docker run --rm -v <data>:/data osrr/pamphlett__segregator:demo \
  roslaunch /catkin_ws/src/segregator/docker/segregator_headless.launch data_dir:=/data src_name:=<a> tgt_name:=<b>
```

On a host whose default Docker runtime is `nvidia`, add `-e NVIDIA_VISIBLE_DEVICES=void`; no GPU is
used.

## Limitations / notes

- Only 3 pairs from KITTI 00 (bundled by the authors). Table II (83,989 pairs over seq. 00/05/06/07/08),
  Table I (seq. 05) and Table IV (seq. 06) need KITTI odometry + SemanticKITTI, which require
  registration; not attempted.
- Ground truth comes from public third-party copies of the KITTI 00 poses and calibration (evo test data,
  MDGAT-matcher), downloaded at pinned commits in the Dockerfile.
- The raw KITTI poses are 1.3-1.6 m / 1.1-1.6 deg off the ICP alignment of these scans; is that because
  the bundled scans are not exactly KITTI frames 0/20/30/4413, or because of KITTI GT/motion
  distortion? Not confirmed. A search over nearby frame indices did not remove the rotation offset.
- `USE_CERT: true` in the shipped YAML gives a wrong pose and a very slow certifier (step 5); the demo
  turns it off. The README's "toy example" figure presumably comes from a different configuration.
- `solve_for_multiclass_with_cov` is called with `src_bg_covariances` for both source and target
  background covariances (upstream example); left as is.
- G-TRIM results vary slightly between runs (<= 0.02 m), presumably from OpenMP in FPFH/PMC.
- Labels in `materials/` may be ground-truth SemanticKITTI labels rather than SPVNAS predictions; the
  paper does not say which labels it used for Table II.
- Image 4.09 GB (ROS perception base). The repo's PMC/Spectra are fetched from GitHub during the build.

## Reviewer note (2026-12-20)
Checked: config/segregator_params.yaml:81 ships `USE_CERT: true`; the first run with it failed (26.6 m / 179.5 deg). The final two runs set USE_CERT=false and print `[demo] RESULT: PASS (12/12 within 2 m / 5 deg)`. Partial is right for three reasons:
- the shipped configuration had to be changed after a failed run;
- only the 4 bundled scans were used, so Tables I, II and IV (full KITTI) were not run;
- the 2 m / 5 deg threshold is far looser than the paper's metrics (APE 0.09 m).
The 1.2-1.8 m error against raw KITTI poses, with ICP-refined ground truth 0.08-0.29 m, is an extra check only. The cause of the raw-pose offset is not confirmed and should not be stated as fact upstream.
