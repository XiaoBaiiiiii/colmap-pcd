---
venue: ICRA
year: 2024
repo: XiaoBaiiiiii__colmap-pcd
url: https://github.com/XiaoBaiiiiii/colmap-pcd
commit: fe5fcb0
paper: "Colmap-PCD: An Open-source Tool for Fine Image-to-point cloud Registration"
languages: C++ (COLMAP 3.8 fork, Ceres, PCL, Qt)
ros: none
upstream_docker: "Dockerfile broken and not for this repository (original COLMAP file: clones colmap/colmap and resets to the branch dev, which no longer exists)"
replication_files: docker/Dockerfile.demo, docker/demo/ (fetch_data.sh, run_demo.sh, evaluate.py, select_pairs.py, move_map.py, whole_map_ba/)
base_image: ubuntu:22.04
gpu_required: "no"
data: "downloaded: the authors' Smith Hall Outdoor set (Google Drive, public): 25 images 107 MB, 450 images 1.87 GB, point cloud 72 MB, intrinsics"
demo: "headless Colmap-PCD on the authors' 25 images (and 450 images on request), compared with Table I, with the LiDAR map and with plain COLMAP on the same matches"
run_command: "docker build -f docker/Dockerfile.demo -t colmap-pcd-demo . && bash docker/demo/fetch_data.sh <data> && docker run --rm -v <data>:/data:ro -v <out>:/out colmap-pcd-demo"
result: partial
result_detail: "Smith Hall: 25/25 and 450/450 images registered to the LiDAR map, scale error -0.36 % (25 images), median point-to-plane distance 6-7 mm; initial image vs Table I: rotation 0.16 deg, but position 0.30 m off with 450 images (0.23-0.25 m with 25), so the 0.05 m criterion written beforehand FAILED"
fixes: "own Dockerfile with PCL, OpenCV, FLANN, LZ4 and SQLite (missing in the README list) and Ceres 2.1.0; command line instead of the GUI; initial image looked up by file name (CPU extraction threads shuffle the ids); pairs preselected for the 450 images; small driver for the whole-map adjustment, which the command line cannot start"
image_size: 3.2 GB
build_minutes: 22
work_minutes: 480 (about 390 of them unattended computing)
date: "2026-12-24"
---

## Summary

Colmap-PCD is a COLMAP fork that registers photos to an existing LiDAR map. The start pose of the first image is given
roughly; points triangulated from the images are tied to LiDAR planes during bundle adjustment. We built it on the CPU,
ran it without the GUI on the authors' Smith Hall Outdoor data (the paper's "Outdoor Dataset1") and compared with
Table I, the only table of the paper.

- The method works on the authors' data: all 25 and all 450 images are registered, in metres and in the map frame.
- Plain COLMAP on the same matches has an arbitrary scale (1 unit = 2.57 m), as the paper says. Aligned to the map on its
  own, it agrees with the scale of Colmap-PCD within 0.5 %.
- The orientation of the initial image matches Table I within 0.2 deg in every run. The position does not: 0.30 m away with 450 images.
  This part of our criterion failed, so the result is **partial**.
- Afterwards we found that the README's optional final adjustment with refined intrinsics brings the position to 0.11 m
  (450 images) and 0.06 m (25 images) of Table I. Was Table I made that way? The paper describes this step as optional
  ("Whole Map BA could be applied") and does not say whether it was used for Table I.
- We found one case where the tool fails because of its frame handling: start poses far from the map origin. A small
  change fixed it in our test (see Steps, 7).

## Repository

COLMAP 3.8 plus `src/lidar/` (map loading, projection, kd-tree) and changes in the mapper and the bundle adjustment.
The README describes only the GUI, but the mapper command has the same `Mapper.*` LiDAR options, and issue #15 gives a
working command sequence. The authors publish no poses or evaluation script. Of the 69 forks, the most starred ones that
we listed have at most 2 stars; the repository has one branch.

## Steps

1. **Target.** Table I gives the final pose of the initial image, started at pose 0. Smith Hall is "Outdoor Dataset1":
   the map in Figs. 7 and 8 has the shape shown in the README picture. There is no ground truth in the paper; Figs. 8 and 9
   are judged by eye.
2. **Pass criterion, written before the first build and run, not changed later:**

   | | Check |
   | --- | --- |
   | C1 | 25 images: all registered |
   | C2 | 25 images: initial image within 0.05 m and 1.0 deg of Table I (the start pose itself is 0.087 m and 3.54 deg away) |
   | C3 | 25 images: median distance of the 3D points to the plane of the nearest LiDAR point at most 0.05 m |
   | C4 | 25 images: scale within 1 % of an independent reference (plain COLMAP aligned to the map by ICP with free scale) |
   | F1-F3 | 450 images: at least 440 registered; C2 and C3 for this model |

3. **Upstream Docker file.** It clones `colmap/colmap` and runs `git reset --hard dev`. `git ls-remote` shows no branch
   `dev` any more, and it would not build this repository anyway. The file is identical to `docker/Dockerfile` of COLMAP 3.8,
   so it is simply a leftover of the original project. We did not build it.
4. **Our build.** Ubuntu 22.04, Ceres 2.1.0 from source (the version named in the README), no CUDA (upstream default),
   2 build jobs. The CMake file also needs PCL, OpenCV, FLANN, LZ4 and SQLite, which the README's list does not name.
   No source file was changed.
5. **25 images, 3 CPUs, no GPU.** SIFT 3 min, exhaustive matching 3.6 min, Colmap-PCD 3.5 min. The camera model must be
   OPENCV with the authors' intrinsics. The first run printed "initial image id 2": with several CPU extraction threads,
   database ids do not follow the file names, while the tool starts from id 1. The demo therefore looks up the id of the
   first file and passes `Mapper.init_image_id1`. C1, C3 and C4 passed, **C2 failed** (0.231 m, 0.148 deg). Two more runs
   on the same matches gave identical numbers. Two further runs with new
   features and matches gave 0.239 m, 0.104 deg and, with the final image and its default user, 0.245 m, 0.178 deg.
   Their scale errors were -0.36 % and -0.44 %. A last run, made to check the files of the
   pull request in a new build, gave 25 of 25 images, 0.245 m, 0.160 deg, a scale error of -0.41 % and the same three failures
   as in step 8.
6. **450 images.** SIFT took 34 min. Exhaustive matching would take about 20 h on 3 CPUs (0.71 s per pair, 101 025 pairs).
   We matched the 1000 largest features of all pairs first (43 min) and then fully matched 6013 pairs: the 25 best partners
   of each image and its next three neighbours (50 min). Colmap-PCD then ran 225 min. F1 and F3 passed, **F2 failed**
   (0.301 m, 0.156 deg). Plain COLMAP on the 450 images was stopped by us after 17 min at image 116; no criterion needs it.
7. **Does the result move with the map?** We moved the map rigidly and gave the same start pose in the new frame.

   | Map moved by | Images registered | Against the unmoved run, 25 images |
   | --- | --- | --- |
   | (5, -3, 0) m, 30 deg | 25 of 25 | position max 0.013 m, rotation max 0.024 deg |
   | (50, -30, 0) m, 150 deg | **2 of 25** | failed |
   | same, released code again | 2 of 25 | failed in the same way |
   | same, only the change of step 8 | 2 of 25 | failed in the same way |
   | same, only the change below | 25 of 25 | position max 0.064 m, rotation max 0.212 deg |
   | same, both changes | 25 of 25 | position max 0.024 m, rotation max 0.067 deg |

   `PcdProj::SetNewImage` (`src/lidar/pcd_projection.cc`, second overload) computes the first 3D points by intersecting the
   viewing ray, in the camera frame, with a plane given in the map frame. This is right when the start pose is 0, as in
   the authors' data sets. For other start poses the first points are misplaced; the first adjustment repairs a small
   offset but not a large one. The paper (Sec. V-C) says that the points are converted to the LiDAR frame; we did not find
   this conversion in the code. The README explains how to set another start pose and does not ask to keep it at 0 or to move
   the map first. This may be related to #19 and to a comment in #13, whose authors set a start pose for their own data
   and failed; we did not have their data. Issues #5 and #26 are rather about NaN values (step 8), and one user
   in #26 and #20 reports a failure although the first image has the standard pose. Moving the map so that the first image
   is near its origin should avoid the problem with the released code. The change we tested:

   ```cpp
   const Eigen::Vector3d normal(a, b, c);
   const Eigen::Vector3d origin = - rot_cw.transpose() * t_cw;
   const Eigen::Vector3d ray = rot_cw.transpose() * Eigen::Vector3d((u - cx)/fx, (v - cy)/fy, 1.0);
   const double depth = - (normal.dot(origin) + d) / normal.dot(ray);
   const Eigen::Vector3d pt_xyz = origin + depth * ray;
   ```

8. **NaN in the adjustment.** In runs 1-3 and in the final run the first bundle adjustment and two more ended with "Residual and Jacobian
   evaluation failed" (3 of 147), the message of issue #8. The run with new features
   and matches (0 of 144) and the 450-image run (0 of 1676) had none. `BundleAdjustmentLidarCostFunction` uses
   `sqrt(r * r)`, whose automatic derivative is not defined at r = 0, and the first points lie exactly on LiDAR
   planes. A comment in issue #5 already pointed at the same function. With the signed distance `weight * r`, which has the same
   squared cost, there were no such failures (0 of 147), and no camera moved by more than 1.4 cm. This change was tested alone;
   the binary with both changes gave the same initial pose, as expected with start pose 0. With the far map and only the change
   of step 7, the three failures are there again (3 of 142). The registration succeeded in spite of them, so in our
   runs they did little harm.
9. **Optional final adjustment (explored after the failure, not part of the criterion).** The README recommends
   "Bundle adjustment" at the end, optionally refining the intrinsics. `colmap bundle_adjuster` does not accept the
   map path, so `docker/demo/whole_map_ba` calls the same controller as the GUI.

   | Initial image, distance to Table I | 25 images | 450 images |
   | --- | --- | --- |
   | mapper only | 0.231 m, 0.15 deg | 0.301 m, 0.16 deg |
   | + whole-map adjustment, intrinsics fixed | 0.226 m, 0.13 deg | 0.303 m, 0.16 deg |
   | + whole-map adjustment, intrinsics refined | **0.057 m**, 0.17 deg | **0.115 m**, 0.46 deg |

   The published intrinsics have zero distortion; the refinement gives k1 = 0.03, k2 = -0.04 and a focal length up to 0.8 %
   longer. The run with the final image went from 0.245 m to 0.056 m in the same way. The position of the initial image along its viewing direction therefore depends on the intrinsics.

## Result

Output of the first 25-image run, `[eval]` lines (shortened):

```
[eval] registered images 25, 3D points 10325, mean reprojection error 2.026 px
[eval]            x[m]     y[m]     z[m]   roll    pitch   yaw [rad]
[eval] Table I   -0.0401   0.0048  -0.0774   0.0208  -0.0515   0.0265
[eval] ours       0.1780  -0.0117  -0.0039   0.0190  -0.0497   0.0264
[eval] ours - Table I: 0.2307 m, 0.148 deg (start pose 0 - Table I: 0.0873 m, 3.540 deg)
[eval] points with a LiDAR point within 1.5 m: 96.9%; distance to its plane: median 0.0059 m, mean 0.0158 m
[eval] plain COLMAP: 25 images, 11333 points; 1 unit = 2.5703 m (scale is free without LiDAR)
[eval] camera centres, plain aligned to Colmap-PCD: RMSE 0.0275 m, max 0.0882 m over 36.8 m
[eval] plain COLMAP to LiDAR (ICP, free scale): scale 2.5796; Colmap-PCD scale error -0.364%
[demo] RESULT: FAIL
```

| Quantity | Paper | 25 images | 450 images | Criterion |
| --- | --- | --- | --- | --- |
| Images registered | 450 (Fig. 8) | 25 of 25 | 450 of 450 | pass |
| Initial image x, y, z [m] (Table I) | -0.040, 0.005, -0.077 | 0.178, -0.012, -0.004 | 0.250, 0.081, -0.050 | **fail** (0.05 m) |
| Initial image roll, pitch, yaw [rad] (Table I) | 0.0208, -0.0515, 0.0265 | 0.0190, -0.0497, 0.0264 | 0.0213, -0.0522, 0.0238 | pass (1 deg) |
| Point-to-plane distance after adjustment (Fig. 11) | near 0 by eye | median 0.006 m | median 0.007 m | pass |
| Scale error against the independent alignment | "accurate scale" | -0.36 % | not measured | pass (1 %) |
| Mean reprojection error (Fig. 12, by eye) | about 7 px | 2.03 px | 2.17 px | none |

Other comparisons:

- The independent alignment (plain COLMAP to the map) puts the initial image at x = 0.057 m, between our result and
  Table I, 0.115 m from Table I. We cannot say which of the three is closest to the truth.
- Camera centres of Colmap-PCD against that alignment: RMSE 0.106 m (25 images).
- A user's result for image IMG_4241 with the 25 images, given in issue #27, is 0.062 m and 0.20 deg from ours. Our build
  therefore behaves like the public tool elsewhere.
- For the 25 images present in both sets, the 25-image and the 450-image models differ by 0.13 m in the median and 0.35 m at most.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/XiaoBaiiiiii__colmap-pcd.git
cd XiaoBaiiiiii__colmap-pcd
docker build -f docker/Dockerfile.demo --build-arg JOBS=2 -t colmap-pcd-demo .
bash docker/demo/fetch_data.sh <data>             # add "full" for the 450 images
mkdir -p <out>
# 25 images, about 11 minutes on 3 CPUs
docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out colmap-pcd-demo
# the same with the optional final adjustment: add  -e WHOLE_MAP_BA=1
# 450 images, about 6 hours on 3 CPUs
docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out -e IMAGES=450_images \
  -e MATCHER=preselect -e PLAIN=0 -e EVAL_ARGS="--min-images 440" colmap-pcd-demo
```

**Exit code.** The branch `osrr-replication` cloned above is the setup used for our runs. There the demo prints `RESULT: FAIL` and exits with 1,
because the 0.05 m limit for the initial image is part of the result. In the files next to this log, the default was
changed **after** the results were known: the demo prints `PIPELINE: OK` and exits with 0 when the images are registered,
the points lie on the map and the scale is right, and it prints the distance to Table I with the words "NOT met". Our original
criterion is still available with `-e EVAL_ARGS="--table1-limit"`, and it still fails.

`docker/demo/move_map.py` makes the moved maps of step 7.

## Limitations / notes

- Only Smith Hall was run, not the indoor (NSH Atrium) or the second outdoor set (NSH Patio).
- The paper does not state the matching mode, the options or a final adjustment for Table I. We used the defaults, exhaustive
  matching for 25 images and preselected pairs for 450. The authors' matches (GPU SIFT) will differ from ours (CPU SIFT).
- The 450-image model was made once. Its scale was not checked independently.
- Fig. 9 (coloured cloud) was not reproduced. Our reprojection error is the average over the final model, not the curve
  over time of Fig. 12, so the two are only roughly comparable.
- In the PDF, the third panel of Fig. 10 (number of planes, outdoor2) shows the same curve as the third panel of Fig. 11
  (distances), with an axis from 0 to 4. It was probably placed there by mistake.
- `IncrementalMapperOptions::GlobalBundleAdjustment()` does not pass on the `Mapper.icp_*_constraint_weight` options, so the
  batch adjustment uses the defaults 100 and 1000 of `BundleAdjustmentOptions`, whatever the user sets (seen in the code, not tested).
- `pose.ply` is written only by a GUI button; on the command line, `Mapper.image_pose_save_folder` has no effect (a comment in
  issue #15 reports this, and in our test the folder stayed empty). `evaluate.py` writes the file in the same format.
- `make install` replaces an existing COLMAP, as both programs are called `colmap` (issue #10); the container avoids this.
- Runs used 3 CPUs (the last tests 2 CPUs) of a shared machine without GPU; times are only indicative.

## Reviewer note (2026-12-24)

- **Recomputed from the saved models with a separate reader:** 25 of 25 and 450 of 450 images registered; the camera centre of IMG_4066.JPG, with the axes of the table (x forward, y left, z up), is 0.23 m (25 images) and 0.30 m (450 images) from Table I. The rotation agrees to about 0.15 deg only with these axes, so the axes are not in doubt. Reading Table I as the inverse translation (map to camera) does not meet the limit of 0.05 m either.
- **Start pose, seen in the source:** in the second `PcdProj::SetNewImage`, the plane (a, b, c, d) comes from a point in map coordinates, the ray `((u-cx)/fx, (v-cy)/fy, 1)` is in the camera frame, and `incremental_mapper.cc` gives the result to the absolute pose solver as map points. This is exact only for the start pose 0. With the moved map, the saved models have 2 of 25 images as released and 25 of 25 with the change; after a rigid alignment the latter differ from run 1 by at most 0.02 m.
- **Why partial:** the pipeline works on the authors' data and its scale is right, but the only table of the paper was not reproduced within the limit fixed beforehand, and only one of the three data sets was run.
