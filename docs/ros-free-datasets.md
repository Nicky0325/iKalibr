# ROS-free datasets

iKalibr's default build provides file-native dataset ingestion and preflight without ROS or
catkin. Legacy rosbag tools remain available with `-DIKALIBR_WITH_ROS=ON`.

```bash
cmake -S . -B build
cmake --build build --parallel
ctest --test-dir build --output-on-failure

build/ikalibr_prog \
  --config config/datasets/aiv5-uturn/profile-joint-lidar-camera-imu.yaml \
  --dataset-root /path/to/aiv5_sequence_extraction \
  --validate-only
```

`ikalibr_imu_intri_calib` accepts the same arguments and additionally requires an
`IMU_INTRINSIC` profile. Both executables return a nonzero status for contract errors. When the
full dependency prefix is available (for example `/opt/ikalibr-deps` in the dev container), CMake
enables `IKALIBR_BUILD_CALIBRATION_ENGINE` and a command without `--validate-only` passes the same
validated `DatasetSource` to the existing solver. Lightweight systems can set that option `OFF`
and build just ingestion/preflight; those binaries require `--validate-only`.

## Manifest contract

The versioned dataset manifest owns raw storage, units, timing, and camera geometry. Recorded-data
paths are interpreted relative to `--dataset-root`; camera calibration documents are relative to
the manifest. See [`config/datasets/aiv5-uturn/dataset.yaml`](../config/datasets/aiv5-uturn/dataset.yaml)
for the six-LiDAR U-turn extraction.

- IMU tables declare a one-character delimiter, named columns, and explicit timestamp, angular
  velocity, and acceleration units. Supported conversions are `s/ms/us/ns`, `rad/s/deg/s`, and
  `m/s^2/g/-g`.
- Camera filenames are timestamps. Every camera declares `image_geometry`, dimensions through the
  chosen intrinsic field, and `GLOBAL` or `ROLLING` shutter metadata.
- LiDAR filenames are scan-start timestamps. Point fields are mapped by name. For the AIV5
  extraction, `point_time = scan_start + timestamp * 2e-6` seconds. Invalid XYZ points are removed
  and the original ring is retained in `IKalibrPoint`.

Camera selection is strict: `UNDISTORTED` uses only `intrinsic` with zero distortion;
`RAW_DISTORTED` uses only `intrinsic_raw` with five Brown-Conrady or four equidistant coefficients.
`intrinsic_hal` is never selected. Missing geometry, bad coefficient counts, inconsistent image
dimensions, duplicate timestamps, non-finite tables, missing PCD fields, and absent time overlap are
fatal errors.

Coefficient vectors use iKalibr's native order: Brown-Conrady is `[k1, k2, k3, t1, t2]` and
equidistant is `[k1, k2, k3, k4]`.

## Workflow profiles

The supplied profiles cover IMU intrinsic, multi-LiDAR–IMU, SfM multi-camera, SfM-free
multi-camera, rolling-shutter camera–IMU, and joint LiDAR–camera–IMU validation. The current
recording intentionally reports missing-capture diagnostics for workflows needing multiple
cameras, rates above 30 Hz, rolling-shutter metadata, or six static IMU placements.

Solver-backed profiles use `solver.calibration_config` for the unchanged estimator settings and
`solver.output_path` relative to `--dataset-root`. The supplied multi-LiDAR and joint profiles have
engine configs; their planar U-turn runs are manual diagnostics rather than convergence gates.

Reference vehicle extrinsics appear only under `evaluation_extrinsics`. The loader never exposes
that section to initialization or solving, so they cannot silently become priors.

## Future capture acceptance

- Record six stationary IMU intervals with distinct declared gravity directions.
- Record at least two synchronized cameras above 30 Hz for SfM-free calibration.
- Declare each stored camera stream as exactly `UNDISTORTED` or `RAW_DISTORTED`.
- Preserve raw and undistorted intrinsic metadata, but select one through the manifest.
- For rolling shutter, record the timestamp row and positive nominal readout duration.
- Preserve LiDAR scan-start filenames, ring values, and the 2 microsecond point-time unit.

Planar-motion observability is a warning. It does not alter factors, initialization, splines, or
convergence criteria.
