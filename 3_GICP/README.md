# GICP LiDAR odometry

Independent C++17 CPU baseline using PCL GICP, Eigen, and Rerun C++ SDK. Source code is in `code/`; `tests/` contains a synthetic direction and identity test. Nothing in the existing projects is modified. The workspace Pixi environment provides PCL 1.15.1, Rerun C++ SDK 0.41.0, and Eigen. Run `pixi install` from the workspace root to install the locked dependencies. The workspace Pixi prefix is appended automatically; compilation and API compatibility have not yet been verified.

```sh
cmake -S 3_GICP -B 3_GICP/build -DCMAKE_BUILD_TYPE=Release
cmake --build 3_GICP/build -j
ctest --test-dir 3_GICP/build --output-on-failure
3_GICP/build/lidar_odometry_gicp
3_GICP/build/lidar_odometry_gicp --sensor lidar1 --no-visualization
3_GICP/build/lidar_odometry_gicp --start-frame 20 --end-frame 29 --mode accumulated
3_GICP/build/lidar_odometry_gicp --start-frame 120 --end-frame 129 --mode individual
3_GICP/build/lidar_odometry_gicp --benchmark --benchmark-runs 3
mkdir -p 3_GICP/results
3_GICP/build/lidar_odometry_gicp --save-rrd 3_GICP/results/gicp.rrd
```

`--help` lists every option. Frame bounds are inclusive, zero-based indices in the timestamp-sorted selected sensor, and default to the full sequence. Equal camera and LiDAR indices do not imply matching timestamps. Dataset defaults to the workspace's `dataset/LiDAR_GangnamStation_B2/B2/release/mapping_lidar_only/sensors`; `--dataset` overrides it. Output and RRD paths must be inside `3_GICP/results`. Benchmark disables visualization and performs independent runs; total time includes loading, preprocessing, registration, accumulation and evaluation, but excludes metadata loading and output creation. The mean fitness is the arithmetic mean of each run's average; it is NA if any run has no successful registrations.

Defaults: `lidar0`, accumulated mode, voxel 0.3, range 0–100, 64 iterations, 2 maximum correspondence distance, 20 covariance neighbors, transformation epsilon 1e-6, maximum mean squared fitness 1, maximum gap 10 seconds, maximum translation 20 and rotation pi radians, and identity initialization. Range, voxel and distance thresholds use the input coordinate units; fitness uses squared units. `--voxel-size 0` disables downsampling; `--initial-guess previous` uses only the previous successful estimated motion, reset after a failure. These thresholds are starting points, not verified physical limits. Rotation convergence threshold and internal correspondence counts are not exposed here.

For `T_A_B`, points in B are mapped to A. The current scan is source and previous scan target, so GICP returns `T_Sprev_Scurr` and accumulated pose is `T_W_Sprev * T_Sprev_Scurr`. Reference Kapture poses are interpreted as `T_SW`, inverted to `T_WS`, and normalized by the inverse of each segment's first reference pose. Reference data is used only for evaluation. A failed pair or a time gap starts a new local segment; subsequent estimates are never joined across the break. Individual mode starts a new segment for each valid pair. Reference and estimated segments have separate local origins and should not be interpreted as a single global map.

CSV filenames use `GICP_<sensor>_...`. `individual_segments` contains pair indices, timestamps (microseconds), sensor, interval (seconds), status, reason, segment, fitness, relative translation error and rotation error (radians), then the row-major 3x4 relative transform `T_prev_curr_ij`. A failed pair has `NA` pose and errors. `registration_metrics` adds original and filtered counts; `NA` correspondence counts and ratios indicate unavailable PCL internals. `trajectory_accu` contains frame, timestamp, segment, translation ATE and row-major 3x4 segment-local pose; failure anchors have `NA` ATE. `reference_trajectory` contains the original world-frame sensor-to-world reference pose. `evaluation` reports translation ATE RMSE, consecutive-pair RPE translation and rotation RMSE, and registration success rate; no SE(3) alignment or scale correction is performed. ATE is measured against each segment's normalized reference; failure anchors are excluded. `benchmark` gives per-run and mean times in seconds, counts, success rate and mean fitness. No reference pose initializes or corrects registration.

The local metadata inspection found 373 records for each sensor, no duplicate timestamps or missing paths, and a maximum gap of 1027.520356 s. A representative PCD header declares binary float x/y/z and 28,416 points. The dataset's coordinate frame, units, overlap, and the consistency of the PCD header and payload have not been established; treat all physical units as unverified until independently checked. Do not interpret the output as validated odometry before confirming the scans are local sensor observations and verifying registration on real frames. Synthetic tests, real registration, Rerun, and CSV execution have not yet been run with the installed PCL. Visualization uses the original source and target in before/after views, transforming the source only once; trajectory coordinates are local to each segment. No blueprint is supplied.
