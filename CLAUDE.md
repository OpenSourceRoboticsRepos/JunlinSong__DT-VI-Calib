# CLAUDE.md

## What this is

DT-VI-Calib (Song, Richard, Olivares-Mendez, "Unleashing the Power of Discrete-Time State Representation:
Ultrafast Target-based IMU-Camera Spatial-Temporal Calibration", ICRA 2026): target-based (AprilGrid)
IMU-camera extrinsic and time-offset calibration. It is a fork of Basalt (Usenko, Demmel et al.) in which the
continuous-time B-spline trajectory of `basalt_calibrate_imu` is replaced by a discrete-time state (one pose,
velocity per image frame) linked by IMU preintegration factors, which makes the optimization much faster.
C++17, CMake, all third-party code vendored under `thirdparty/` (no git submodules).

## Layout

- `src/calibrate.cpp` -> `basalt_calibrate`: camera intrinsics/extrinsics (unchanged Basalt pipeline, run
  headless: load, detect corners, init intrinsics/poses/extrinsics, optimize until converged, save
  `calibration.json` in `--result-path`).
- `src/calibrate_imu.cpp` -> `basalt_calibrate_imu`: the paper's method. Headless loop over `td_set`
  (default `{50}` ms; the IMU timestamps are shifted by this value when loading, the optimizer must
  recover it), loads `calibration.json` and the cached corners from `--result-path`, optimizes until
  converged and prints `T_i_c<i>`, gravity, `cam_time_offset` per iteration and `total opt_time`. It does
  not save the IMU calibration.
- `src/calibration/cam_imu_calib.cpp`, `include/basalt/optimization/spline_optimize.h` (despite the name,
  holds the discrete-time formulation: per-frame states, `IntegratedImuMeasurement` preintegration between
  frames, time-offset update), `spline_linearize.h`.
- `data/aprilgrid_6x6.json` (TUM-VI target), `data/tumvi_512_ds_calib.json` (Basalt's reference
  TUM-VI 512 calibration), other Basalt configs; `doc/` is Basalt's original documentation.
- `thirdparty/`: basalt-headers (Eigen 3.4, Sophus, cereal), Pangolin, opengv, apriltag, ROS bag reader,
  CLI11, magic_enum, json.
- `docker/b_image_bionic`, `docker/b_image_focal`: upstream Basalt CI toolchain images (do not build code).

## Build / run (upstream)

```bash
./scripts/install_deps.sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j8
./basalt_calibrate --dataset-path dataset-calib-imu1_512_16.bag --dataset-type bag \
  --aprilgrid data/aprilgrid_6x6.json --result-path out/ --cam-types ds ds
./basalt_calibrate_imu --dataset-path dataset-calib-imu1_512_16.bag --dataset-type bag \
  --aprilgrid data/aprilgrid_6x6.json --result-path out/ --gyro-noise-std 0.000282 \
  --accel-noise-std 0.016 --skip-images 1
```

`--skip-images 1|2|4` = 20/10/5 Hz images. Change `td_set` in `src/calibrate_imu.cpp` to try other offsets.

## Docker (replication)

- `docker/Dockerfile.demo` (`ubuntu:20.04`, apt deps only, `-DCXX_MARCH=x86-64` instead of `native`,
  builds only `basalt_calibrate` and `basalt_calibrate_imu` with `-j3`, runs as non-root user `calib`).
  The upstream `docker/b_image_focal` fails (Intel RealSense apt repo no longer resolves) and only
  provides a toolchain anyway.
- `docker/demo/fetch_data.sh <data>`: downloads TUM-VI `dataset-calib-imu1_512_16.bag` (1.0 GB, md5 check).
- `docker/demo/run_demo.sh` (default CMD): camera calibration, then IMU-camera calibration, then
  `docker/demo/check_result.py` compares the estimated time offset with the injected 50 ms (< 5 ms) and
  T_i_c with `data/tumvi_512_ds_calib.json` (< 1 cm, < 1 deg); prints `[demo] RESULT: PASS|FAIL`.
  Env: `DEMO_BAG`, `DEMO_SKIP_IMAGES`, `DEMO_OUT` (default: fresh temp dir).

```bash
docker build -f docker/Dockerfile.demo -t osrr/junlinsong__dt-vi-calib:demo .
docker/demo/fetch_data.sh <data>
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/junlinsong__dt-vi-calib:demo
```

CPU only; no GPU, no ROS installation (rosbag reading is vendored).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/junlinsong__dt-vi-calib:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/junlinsong__dt-vi-calib:demo osrr/junlinsong__dt-vi-calib:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
