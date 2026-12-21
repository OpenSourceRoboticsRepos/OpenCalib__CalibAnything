# CLAUDE.md

## What this is

CalibAnything: target-less, zero-training LiDAR-camera extrinsic calibration
(Luo, Yan, Li, "Calib-Anything: Zero-training LiDAR-Camera Extrinsic Calibration
Method Using Segment Anything", ICRA 2024, arXiv 2306.02656). Image masks come from
Segment Anything (SAM, run offline); the C++ program scores an extrinsic by the
consistency of LiDAR point attributes (normal, intensity, segment class) inside each
projected mask and searches for the best extrinsic around an initial guess.

## Build

Needs PCL 1.10, OpenCV, Eigen 3, jsoncpp (static `libjsoncpp.a`), Boost.system.

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j3
# -> bin/run_lidar2camera
```

On Ubuntu 20.04 / OpenCV 4 the sources need `#include <random>` and
`opencv2/imgproc/types_c.h` (for `CV_HSV2BGR`); `docker/compat.cmake` injects both
with `-DCMAKE_PROJECT_INCLUDE=docker/compat.cmake`, so no upstream file is edited.

## Run

```
./bin/run_lidar2camera <data>/calib.json
```

Outputs go to the current directory: `init_proj*.png`, `gt_proj*.png`,
`refined_proj*.png`, `extrinsic.txt`; with ground truth available the final
`Error(roll pitch yaw x y z)` is printed. Sample data (5 KITTI frames, 10 nuScenes
frames, SAM masks included): Google Drive link in README.md.

Mask preprocessing (Python, numpy + cv2): `python processed_mask.py -i masks -o processed_masks`
(keeps only a band near the edge of large masks).

## Architecture

- `src/run_lidar2camera.cpp` – reads `calib.json` (intrinsics, initial and GT extrinsic,
  file lists, search parameters), runs `Calibrator`, writes `extrinsic.txt`.
- `src/calibration.cpp` / `include/calibration.hpp` – point-cloud preprocessing
  (pre-filter by the initial extrinsic +/- search range, downsampling, normals, plane
  extraction + Euclidean clustering into segments), `CalScore` (consistency loss
  averaged over frames), `Calibrate` (multi-threaded random search; range halves each
  round from search_range+0.5 deg until < 0.3 deg), projection visualisation.
- `include/dataloader.hpp` – mask PNG / PCD / KITTI bin loading.
- `include/utility.hpp` – transforms, variable grids, weighted means.

## Docker

- `Dockerfile` (Ubuntu 20.04) builds the binary and downloads the authors' sample
  data (sha256-checked) into `/data`; non-root user `calib`.
- `docker/run_demo.sh` (default CMD): KITTI and nuScenes examples with the authors'
  configs, then KITTI with N perturbed initial guesses (`docker/calib_tools.py
  make-config`), errors computed by `docker/calib_tools.py error`, ends with
  `[demo] RESULT: PASS|FAIL`.

```
docker build -t osrr/opencalib__calibanything:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/opencalib__calibanything:demo
```
