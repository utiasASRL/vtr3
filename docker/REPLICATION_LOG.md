---
venue: ICRA
year: 2025
repo: utiasASRL__vtr3
url: https://github.com/utiasASRL/vtr3
commit: bdb40d8
paper: "Radar Teach and Repeat: Architecture and Initial Field Testing"
languages: C++, Python
ros: ROS 2 Humble
upstream_docker: "yes (Dockerfile, Dockerfile.CPU, Docker Hub images with the dependencies)"
replication_files: docker/Dockerfile.demo, docker/demo/entrypoint.sh, docker/demo/run_demo.sh, docker/demo/fetch_fomo.py, docker/demo/make_config.py, docker/demo/replay.py, docker/demo/evaluate.py, docker/demo/verdict.py, docker/demo/gnss_frame_check.py, docker/demo/gnss_frames.json
base_image: utiasasrl/vtr3:cpu-latest (pinned by digest)
gpu_required: "no"
data: "FoMo dataset (public bucket, CC BY 4.0), Red loop, five sessions, 4.5 GB of radar, gyro and GNSS; the paper's own recordings are not public"
demo: radar teach on one recorded 303 m drive and repeats on drives of other days, headless; lateral offset estimated by VT&R3 against GNSS
run_command: docker build -t vtr3-radar-demo -f docker/Dockerfile.demo docker && docker run --rm -v vtr3_data:/data vtr3-radar-demo
result: partial
result_detail: "radar T&R compiled and run on public FoMo recordings (paper's own data not public, real-robot closed loop and Table II not testable): 4 of 4 repeats localized over 99.7-99.8 % of a 303 m loop, two runs; preset accuracy criterion NOT met: lateral localization error 0.19-1.09 m RMSE against the published ground truth (limit 0.157 m, from Table II); after removing a 0.3-2 m shift between the GNSS session frames, measured independently with lidar, 0.041-0.058 m (paper-derived range 0.031-0.157 m), a correction made after the result was known"
fixes: "traj_qc_diag reduced from 6 to 3 elements (the default radar configuration aborts at start: Qc diagonal malformed); one wrongly indented line in the configuration of fomo_rtr_wrapper; own player, evaluation and lidar check of the GNSS frames; upstream files unchanged"
image_size: 7.37 GB
build_minutes: 17
work_minutes: 110
date: "2026-12-25"
---

## Summary

The paper adds a radar pipeline to VT&R3: a robot is driven once along a route (teach) and then follows
it alone (repeat), with a spinning radar and a gyro. Its results are 40 autonomous repeats (11.8 km) of a Clearpath
Warthog on four routes, with a lateral path-tracking error of 5.6 to 12.1 cm RMSE measured by GPS (Table II).
**These recordings are not public and the numbers come from a real robot in closed loop, so Table II itself
could not be reproduced.**

Instead, the radar pipeline was compiled and run on public recordings of the FoMo dataset, which the same
group uses for radar teach and repeat: same type of robot, radar at 4 Hz, a gyro, post-processed GNSS, a loop of
303 m. One session is the teach, four sessions from 90 days before to 40 days after are the repeats.

- Teach: odometry for all 727 scans, path length 303.2 m (GNSS 302.6 m).
- All four repeats are localized over 99.7 to 99.8 % of the route, in two complete runs.
- **The criterion written before the first run was not met**: with the published ground truth the
  lateral localization error is 0.19 to 1.09 m RMSE; the limit was 0.157 m in 3 of 4 repeats.
- The cause was then found in the ground truth: the GNSS frames of the sessions are shifted against each other
  by 0.3 to 2 m. The shift was measured with the lidar only, without radar or VT&R3.
  With it removed the error is **0.041 to 0.058 m RMSE** in all four repeats. This correction was made after the
  result was known, so it does not turn the criterion into a pass.

## Repository

- Paper: Qiao, Krawciw, Lilge, Barfoot, ICRA 2025, DOI 10.1109/ICRA55743.2025.11128412, arXiv 2409.10491.
- The work of the paper entered `main` with pull request 227 "Radar gyro integration" (commit 0d2c95c3,
  2024-11-25). The replication uses the later commit bdb40d8. The paper-time commit was not built. It has a
  separate 100 Hz gyro odometry module, which the default configuration no longer enables; the gyro is now used
  inside the ICP odometry.
- "Reproducing Results" in the README covers only a paper of IROS 2022. The sample data of the wiki are lidar and
  camera, not radar. The group's `vtr3_testing` repository refers to local folders of the authors.
- `utiasASRL/fomo_rtr_wrapper` (commit 8916381) holds the group's configuration for radar T&R on FoMo.
  It pins another branch of VT&R3 (`hotfix/covariance_bug`), so the results here are not those of the FoMo paper.

## Steps

1. Base image: the authors' `cpu-latest` (2.7 GB download, 6.9 GB), which has the dependencies but no
   sources. `Dockerfile.CPU` was not built from scratch.
2. Sources and submodules cloned at bdb40d8; only the radar pipeline is compiled (`VTR_PIPELINE=RADAR`, Release,
   2 build jobs, 17 min).
3. The node aborted at start with "Qc diagonal malformed. Must be 3 elements!". The radar odometry works in SE(2)
   since October 2025 and needs three values in `odometry.icp.traj_qc_diag`, but the
   configuration for FoMo and the repository's own `config/navtech_warthog_default.yaml` have six. The abort was
   confirmed with the unmodified default file (still six values in `main` at 7a00e4a4). The branch `dro_rtr` of the
   repository already has `[1.0, 0.001, 0.001]` in this file (commit ea16a940, 2026-08-24; later 0.01 for yaw). The demo keeps the values of x, y and yaw,
   `[1.0, 0.001, 0.001]`, the same as in the group's configuration for Boreas.
4. The FoMo configuration is not valid YAML (one space too many before `modified_cacfar`); repaired when the
   image is built.
5. Own player: publishes scans, gyro (minus the bias of the calibration file) and transforms, sends the same
   mission commands as `fomo_rtr_wrapper`, and waits for the odometry of each scan.
6. Own evaluation: lateral offset from the teach path at each localization, once from VT&R3 and once from GNSS.

## Result

Table II, Radar T&R, lateral RMSE in m (GPS-measured / estimated by T&R): Parking 0.056 / 0.025, Mars Dome
0.075 / 0.027, Grassy 0.121 / 0.036. The RMSE of the difference of both must lie between their difference and
their sum: 0.031 to 0.081, 0.048 to 0.102 and 0.085 to 0.157 m. The last value was the limit.

Lateral localization error (T&R-estimated minus GNSS-measured) with the teach of 2025-09-24, runs 1 / 2:

| Repeat | Route covered | RMSE, published ground truth (m) | RMSE, GNSS frames aligned (m) | Max, aligned (m) | Shift of the GNSS frame, east, north (m) |
|---|---|---|---|---|---|
| 2025-08-20 | 99.7 % | 1.093 / 1.093 | 0.058 / 0.057 | 0.213 / 0.209 | -1.77, 0.85 |
| 2025-11-03 (night, rain) | 99.8 % | 0.188 / 0.189 | 0.041 / 0.043 | 0.134 / 0.133 | -0.28, 0.15 |
| 2025-10-14 | 99.8 % | 0.188 / 0.188 | 0.054 / 0.056 | 0.152 / 0.153 | 0.32, -0.12 |
| 2025-06-26 | 99.7 % | 0.939 / 0.935 | 0.053 / 0.055 | 0.138 / 0.161 | -0.70, 1.37 |

- Criterion: teach (A) met, coverage (B) met, accuracy (C) **not met** (0 of 4 repeats) in both runs.
- Why the shift is in the ground truth: at eight places of the loop a lidar scan of each session was registered with
  the teach session. GNSS and lidar differ by the same vector everywhere (standard deviation 3 to 6 cm), and the
  ground truth is given for that same lidar. The radar results alone, fitted to a constant shift, give
  the same vectors within about 5 cm.
- Longitudinal error with aligned frames: 0.05 to 0.16 m RMSE. Odometry drift of the teach: 1.3 to 1.8 % over 100 to
  300 m (in 2D, not comparable with a number of the paper).
- Time per scan from sending to odometry: median 0.20 to 0.27 s, indicative only.
- With the radar settings of the repository itself (`navtech_warthog_default.yaml`, repaired as in step 3, with the range
  bin and encoder size of the FoMo radar), repeat 2025-11-03, one run: 0.205 m RMSE with the published
  ground truth, 0.057 m with aligned frames.
- The default `docker run`, with its own download, repeat 2025-11-03: 0.193 m and 0.044 m.
- Run 1 used an earlier version of the player (gyro bias passed as a parameter, queue of the configuration file); all other
  runs used the final one.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/utiasASRL__vtr3.git
cd utiasASRL__vtr3
docker build -t vtr3-radar-demo -f docker/Dockerfile.demo docker
# one teach and one repeat (downloads 1.8 GB)
docker run --rm -v vtr3_data:/data vtr3-radar-demo
# all four repeats of the table (4.5 GB)
docker run --rm -v vtr3_data:/data -e REPEATS="2025-08-20/red_2025-08-20-10-42 2025-11-03/red_2025-11-03-18-30 2025-10-14/red_2025-10-14-11-41 2025-06-26/red_2025-06-26-10-31" vtr3-radar-demo
# the shift of the GNSS frames, from the lidar
docker run --rm -v vtr3_data:/data vtr3-radar-demo python3 /opt/demo/gnss_frame_check.py /data 2025-09-24/red_2025-09-24-10-45 2025-11-03/red_2025-11-03-18-30
```

These are the commands of the replication branch, whose demo ends with exit code 1, because the accuracy criterion uses
the published ground truth. In the branch of this pull request the demo prints each criterion separately (C is still
FAIL) and the exit code covers A and B only; `-e STRICT=1` includes C.

## Limitations / notes

- Not checked: autonomous driving, path-tracking error, the 100 % autonomy rate and the comparison with lidar
  T&R. The FoMo sessions were driven by hand, up to 4 m from the teach path (GNSS), so only localization is tested.
- A closed-loop test with an own simple simulator (synthetic radar images) was tried twice and given up: the MPC reported
  an infeasible problem and stopped the robot after about 2 m. The cause was not found; the simulator may
  be at fault, so this says nothing about the controller. It is not part of the files.
- Other data, other places and a later version of the code than in the paper.
- The code is compiled with `-march=native`, so the image should be built on the type of CPU that runs it.

## Reviewer note (2026-12-25)

- **The shift of the GNSS frames was tested in another way**, from the radar results only: one constant shift per repeat, fitted on the first half of the loop, explains the second half as well (second half, run 1: 1.17 to 0.15 m, 0.20 to 0.05 m, 0.21 to 0.06 m, 1.04 to 0.09 m; a linear approximation, so slightly larger than the values of the table). It agrees with the lidar shift within 6 cm in each direction, for all four repeats in both runs.
- **Not in the text above:** the first version of the lidar check gave inconsistent vectors (standard deviation up to 2 m), because it left out that the lidar is mounted turned by 180° (`calib/transforms.json`). The final version includes it.
- **Not in the text above:** with the radar settings of the repository itself the teach path is 287.6 m long, 5.0 % shorter than with GNSS (302.6 m), and the odometry drift is 1.5 to 4.3 %. With the group's FoMo settings it is 303.2 m. The repository's settings were made for another model of radar, so this is no fault by itself.
- Coverage, scans and errors of all runs were read again from the raw files and agree. The criterion was not met and stays so; `partial`.

## Test of this branch (2026-12-25)

- Built from `main` at 7a00e4a4 (the results above are from bdb40d8). The radar code did not change in between. One run
  of the teach and all four repeats, RMSE with the published ground truth / with aligned frames: 2025-08-20 1.093 / 0.056 m,
  2025-11-03 0.186 / 0.039 m, 2025-10-14 0.187 / 0.054 m, 2025-06-26 0.942 / 0.055 m. Route covered 99.7 to 100.0 %, teach
  path 303.3 m, drift 1.3 to 1.8 %. Criteria A and B met, C not met, as before.
- **One change in the evaluation, made after this run.** In repeat 2025-06-26 the node also localized the last scans, taken when the
  robot had passed the end of the teach path by up to 1.05 m. There is no lateral offset there, but the evaluation counted the
  distance to the last point of the path, with an arbitrary sign: 0.231 m RMSE and 2.377 m maximum with aligned frames. VT&R3 and
  GNSS agree on that part (1.24 and 1.06 m past the end, 0.05 and 0.01 m sideways). These positions are now left out. The two earlier runs, evaluated
  again, change by at most 0.001 m. Criterion C fails with both versions.
- Coverage (B) only counts where the node reports a localization. It does not show that the position is right; only the
  error does. A run with the untouched radar constants of `navtech_warthog_default.yaml` (encoder size of another radar)
  gave 99.9 % coverage with a teach path of 128.7 m, which A detects.
- `traj_qc_diag`: the SE(2) odometry became the default in commit d1a317c9 (2025-10-14, pull request 246). Two files in `config/` are for
  the radar pipeline, `navtech_warthog_default.yaml` and `navtech_warthog_virtual.yaml`, and both still have six values; there
  is none for the radar-lidar pipeline. With both files unmodified the node aborts. With only this line changed, it gets past this point
  and then asks for the transforms of the robot.
- No transform between the sessions of FoMo is documented (paper, website, SDK, files of the sessions). The maintainers
  say in issue 21 of fomo-sdk that the ground truth is in a global frame (NAD83, MTM zone 7) and that estimate and ground truth have to be
  aligned for an evaluation; their own evaluation aligns each trajectory separately.
- The Python files were formatted with the `.style.yapf` of the repository, and the output of the demo was changed: one line
  per criterion, and an exit code for A and B.
- With the radar settings of the repository itself (repaired, FoMo radar constants), one run at 7a00e4a4, repeat 2025-11-03: teach path
  288.1 m (4.8 % short), drift 1.4 to 4.1 %, 0.205 m RMSE with the published ground truth, 0.058 m with aligned frames.
