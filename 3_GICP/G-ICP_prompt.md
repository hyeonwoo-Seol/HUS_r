# Implement a New GICP-Based LiDAR Odometry Project

## 1. Project Objective

The existing project estimates relative rotation matrices (R) and translation vectors (t) between consecutive image frames using feature extraction, feature matching, Essential Matrix estimation, and pose recovery.

I want to create a new, independent LiDAR odometry project that estimates relative poses between consecutive 3D point clouds using Generalized Iterative Closest Point (GICP).

Create a new directory named:

`3_GICP/`

The new project must use the same NAVER LABS Gangnam Station B2 dataset environment as the existing project, but it must use LiDAR point clouds instead of camera images for pose estimation.

The primary objectives are:

- Estimate relative rotation and translation between consecutive LiDAR frames using GICP.
- Accumulate relative transformations to reconstruct the LiDAR trajectory.
- Compare the estimated trajectory with the dataset-provided reference trajectory.
- Visualize point clouds, registration results, and trajectories using Rerun.
- Export numerical results to CSV files for subsequent analysis.

## 2. Preserve the Existing Project

Before implementing anything, thoroughly inspect the existing project, including its source files, directory structure, CMake configuration, command-line arguments, trajectory accumulation logic, CSV output format, and Rerun visualization implementation.

Reuse existing architectural patterns and utility functions where appropriate.

However:

- Do not modify, delete, rename, or relocate existing source files.
- Do not change the behavior of the existing Essential Matrix-based project.
- Do not modify or duplicate the original dataset.
- Keep the new implementation independent from the existing visual odometry executables.
- Place all newly created source files, configuration files, build files, documentation, and experimental results inside `3_GICP/`.

The existing project should remain fully functional after the implementation.

## 3. Dataset Location and Format

The LiDAR dataset metadata files are located in:

`rerun_project/dataset/LiDAR_GangnamStation_B2/B2/release/mapping_lidar_only/sensors/`

The directory contains the following Kapture 1.1 metadata files:

- `records_lidar.txt`
- `sensors.txt`
- `trajectories.txt`

According to the standard Kapture format, the PCD files should be located under `sensors/records_data/`.

Inspect the actual local dataset directory to verify the point cloud paths before implementing the dataset loader.

### 3.1. records_lidar.txt

This file contains the following columns:

`timestamp, device_id, point_cloud_path`

Example records:

```
1575338096814421, lidar0, lidar0/1575338096814421.pcd
1575338096814421, lidar1, lidar1/1575338096814421.pcd
1575338098827682, lidar0, lidar0/1575338098827682.pcd
1575338098827682, lidar1, lidar1/1575338098827682.pcd
```

The supplied metadata contains 746 point cloud records, consisting of 373 timestamps for each of the two LiDAR sensors.

The dataset loader must:

- Ignore comment lines beginning with `#` and empty lines.
- Parse timestamps using 64-bit integers.
- Parse the device ID and relative PCD file path.
- Group point cloud records by sensor ID.
- Sort each sensor sequence by timestamp.
- Resolve PCD paths relative to the actual dataset directory.
- Validate that each required PCD file exists.
- Detect missing or duplicate records.
- Calculate the actual time interval between consecutive timestamps.

Do not treat consecutive rows belonging to different LiDAR sensors as consecutive temporal frames.

Most consecutive timestamps are approximately two seconds apart. However, the final timestamp is separated from the preceding timestamp by approximately 1,027.52 seconds.

Detect abnormally large temporal gaps using a configurable threshold and do not perform normal scan-to-scan pose accumulation across such gaps.

### 3.2. sensors.txt

The file defines two LiDAR sensors:

```
# kapture format: 1.1
# sensor_id, name, sensor_type, [sensor_params]+
lidar0, , lidar
lidar1, , lidar
```

Support selecting either `lidar0` or `lidar1` through a command-line argument.

Use `lidar0` as the default sensor for the initial implementation.

Process the two sensors independently. Do not merge their point clouds without first verifying their coordinate systems and obtaining a valid inter-sensor extrinsic transformation.

### 3.3. trajectories.txt

This file contains the following columns:

`timestamp, device_id, qw, qx, qy, qz, tx, ty, tz`

Parse the quaternion and translation vector for every timestamp and sensor.

Match each reference pose to its corresponding point cloud using both the timestamp and the device ID.

Follow the Kapture pose convention, in which the stored pose represents a world-to-sensor transformation.

Convert the quaternion into a rotation matrix using the correct quaternion component order.

For a stored transformation:

T_SW = [R_SW, t_SW; 0, 1]

Compute its inverse:

T_WS = inverse(T_SW)

The sensor position in world coordinates is therefore:

p_W = -transpose(R_SW) * t_SW

Do not directly interpret the stored translation vector as the sensor position in world coordinates.

Verify the pose convention against the dataset documentation and the existing project's pose visualization implementation.

Use the reference trajectory only for visualization and evaluation. Do not use reference poses to initialize, guide, correct, or optimize GICP registration.

## 4. Implementation Language and Libraries

Use C++17 or a newer C++ standard if required by the existing project.

Use the following libraries:

- Point Cloud Library (PCL)
- Eigen
- Rerun C++ SDK
- CMake

Use PCL's standard GICP implementation:

`pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ>`

Inspect the locally installed library versions and use APIs that are compatible with the actual development environment.

Use a CPU-based implementation as the initial baseline.

Do not implement VGICP, NDT, visual feature matching, or other registration algorithms at this stage.

Do not introduce unnecessary external dependencies.

## 5. Project Directory Structure

Organize the new project into independent modules, following the architectural style of the existing project where practical.

Use a structure similar to the following:

```
3_GICP/
├── CMakeLists.txt
├── README.md
├── include/
│   ├── dataset_loader.hpp
│   ├── point_cloud_preprocessor.hpp
│   ├── gicp_registration.hpp
│   ├── pose_accumulator.hpp
│   ├── trajectory_evaluator.hpp
│   ├── csv_writer.hpp
│   └── rerun_gicp_visualizer.hpp
├── src/
│   ├── dataset_loader.cpp
│   ├── point_cloud_preprocessor.cpp
│   ├── gicp_registration.cpp
│   ├── pose_accumulator.cpp
│   ├── trajectory_evaluator.cpp
│   ├── csv_writer.cpp
│   ├── rerun_gicp_visualizer.cpp
│   └── lidar_odometry_main.cpp
├── tests/
├── build/
└── results/
```

Adjust the exact directory structure if necessary to remain consistent with the existing project's conventions.

Avoid placing the entire implementation in a single C++ source file.

## 6. Point Cloud Loading and Preprocessing

Load LiDAR point clouds using PCL's PCD loading functions.

Before implementing registration, inspect representative PCD files and verify:

- Available point fields.
- Point count.
- Coordinate ranges.
- Coordinate units.
- Whether the points are expressed in the local LiDAR coordinate system or an already transformed global coordinate system.
- Whether consecutive scans have sufficient three-dimensional geometric structure and overlap.

If the point clouds are already expressed in global coordinates, report this issue explicitly and do not treat them directly as raw local LiDAR observations for independent odometry.

Implement configurable preprocessing, including:

- Removal of NaN and infinite points.
- Optional minimum and maximum range filtering.
- Optional Voxel Grid downsampling.
- Validation of empty or insufficiently populated point clouds.

Keep the original point clouds unchanged.

Record the number of points before and after preprocessing.

Do not apply dataset-provided reference poses to the input point clouds before GICP registration.

## 7. GICP Registration

Implement scan-to-scan registration between consecutive point clouds belonging to the same LiDAR sensor.

For each frame pair:

- Use the current point cloud as the Source Point Cloud.
- Use the previous point cloud as the Target Point Cloud.
- Initialize and configure the GICP registration object.
- Perform registration.
- Retrieve the estimated rigid transformation matrix.
- Extract the 3 × 3 rotation matrix R and the 3 × 1 translation vector t.
- Validate the registration result.

The GICP objective must correspond to covariance-weighted registration between source and target points:

```
e_i = b_i - (R * a_i + t)

C_i = C_B_i + R * C_A_i * transpose(R)

E(R, t) = sum(
    transpose(e_i) * inverse(C_i) * e_i
)
```

Here:

- `a_i` is a source point.
- `b_i` is its corresponding target point.
- `C_A_i` is the source point covariance.
- `C_B_i` is the target point covariance.
- `R` and `t` are the estimated rigid transformation parameters.

Allow PCL's GICP implementation to handle neighborhood searches, covariance estimation, correspondence searches, and numerical optimization.

Do not redundantly implement these internal operations unless explicitly required.

Expose configurable GICP parameters, including:

- Maximum number of iterations.
- Maximum correspondence distance.
- Number of neighbors used for covariance estimation.
- Transformation convergence threshold.
- Rotation convergence threshold, if supported.
- Fitness-related acceptance threshold.
- Voxel leaf size.

Use identity initialization for the initial baseline.

Optionally support initialization using the previously estimated relative motion, but never use the dataset-provided reference trajectory as an initial guess.

Do not normalize the estimated translation vector. Preserve its actual magnitude in the verified point cloud coordinate units.

## 8. Relative Transformation and Pose Accumulation

Use a consistent and explicitly documented coordinate transformation convention.

Let:

- `T_A_B` transform points from coordinate system B into coordinate system A.
- `S_k` represent the current LiDAR coordinate system.
- `S_(k-1)` represent the previous LiDAR coordinate system.
- `W` represent the trajectory reference coordinate system.

Because the current point cloud is the source and the previous point cloud is the target, GICP should return:

`T_Sprev_Scurr`

This transformation maps current-frame points into the previous-frame coordinate system.

Initialize the first estimated global pose as:

`T_W_S0 = Identity`

Accumulate the relative transformations as follows:

`T_W_Scurr = T_W_Sprev * T_Sprev_Scurr`

Use Eigen homogeneous transformation matrices for pose accumulation.

Store accumulated poses using double precision.

Extract the estimated sensor position from the translation component of the accumulated sensor-to-world transformation.

Explicitly verify the transformation direction through a synthetic point cloud registration test with a known rotation and translation.

Do not invert the registration transformation unnecessarily.

## 9. Registration Failure Handling

Do not assume that every GICP registration succeeds.

Validate each registration using available indicators, including:

- GICP convergence status.
- Fitness score.
- Number or proportion of valid correspondences, when available.
- Finite transformation matrix elements.
- Rotation matrix validity.
- Physically plausible relative motion.
- Temporal continuity.

Use configurable thresholds rather than undocumented hard-coded assumptions.

If a registration fails:

- Record the failure and its reason.
- Do not accumulate the invalid transformation.
- Continue attempting registration between subsequent consecutive frames.
- Preserve independently estimated relative transformations whenever available.
- Do not silently concatenate disconnected trajectory segments.

Support two processing modes consistent with the existing project's approach:

### Accumulated Mode

Accumulate valid consecutive transformations to reconstruct a continuous trajectory.

If a transformation fails, terminate the current continuous trajectory segment. Subsequent valid registrations may start a new local segment, but must not be represented as a continuation of the previous global trajectory.

### Individual Mode

Independently estimate the relative transformation for every consecutive frame pair.

Save the result of each pair regardless of whether previous registrations succeeded.

For any failed pair, save an explicit failure status rather than a fabricated transformation.

## 10. Reference Trajectory Comparison

Construct the reference trajectory using the dataset-provided poses for the selected LiDAR sensor.

For comparison with the estimated trajectory, normalize the reference poses relative to the first frame of each evaluated continuous segment:

`T_ref_normalized_k = inverse(T_ref_0) * T_ref_k`

Ensure that the estimated and reference trajectories use the same:

- Coordinate transformation convention.
- Coordinate units.
- Sensor ID.
- Timestamp correspondence.
- Initial reference frame.

Compute the following evaluation metrics where applicable:

- Absolute Trajectory Error (ATE).
- Relative Pose Error (RPE).
- Relative translation error.
- Relative rotation error.
- Translational RMSE.
- Registration success rate.

Use rigid SE(3) alignment only as an optional, explicitly reported evaluation method.

Do not apply Sim(3) scale correction to improve GICP results.

Do not hide registration failures or evaluate disconnected trajectory segments as if they formed one continuous trajectory.

## 11. Rerun Visualization

Inspect and reuse the existing project's Rerun visualization style and SDK integration where appropriate.

Visualize the following data:

- Original source point cloud.
- Original target point cloud.
- Transformed source point cloud after GICP registration.
- Target point cloud used for registration.
- Estimated LiDAR trajectory.
- Dataset-provided reference trajectory.
- Estimated LiDAR sensor coordinate axes.
- Current frame index and timestamp.
- Registration convergence status and fitness score.

Use distinct and consistent colors for the source cloud, target cloud, registered cloud, estimated trajectory, and reference trajectory.

Provide views that make it possible to visually inspect point cloud alignment before and after registration.

Ensure that point cloud coordinates are not transformed twice through both explicit point transformations and Rerun entity transforms.

Support recording the visualization to an `.rrd` file.

If the existing project uses an `.rbl` blueprint, implement an equivalent blueprint suitable for LiDAR odometry.

Provide an option to disable visualization during benchmarking.

## 12. CSV Output

Save all experimental results inside the `3_GICP/results/` directory.

Use a naming convention consistent with the existing project where practical.

Generate at least the following files:

```
GICP_lidar0_trajectory_accu.csv
GICP_lidar0_individual_segments.csv
GICP_lidar0_reference_trajectory.csv
GICP_lidar0_registration_metrics.csv
GICP_lidar0_benchmark.csv
```

Automatically change the sensor identifier in the filenames when `lidar1` is selected.

Save the following information as applicable:

- Source and target frame indices.
- Source and target timestamps.
- Sensor ID.
- Time interval between frames.
- Registration success or failure.
- Failure reason.
- Original source and target point counts.
- Preprocessed source and target point counts.
- Number of correspondences, if available.
- Correspondence ratio, if available.
- Fitness score.
- Relative rotation matrix.
- Relative translation vector.
- Accumulated pose.
- Reference pose.
- Relative rotation error.
- Relative translation error.
- Trajectory segment ID.

Document the meaning and units of all CSV columns.

Do not report unavailable internal metrics as zero. Use an explicitly documented unavailable value instead.

## 13. Benchmarking

Inspect the existing project's benchmark implementation and preserve its general behavior.

Provide a `--benchmark` option for the GICP project.

Perform three independent runs by default, with identical dataset selections and registration parameters.

Reset all pose accumulation, registration state, and timing measurements between runs.

Measure and save:

- Total execution time.
- Point cloud loading time.
- Point cloud preprocessing time.
- GICP registration time.
- Pose accumulation time.
- Number of processed frame pairs.
- Number of successful registrations.
- Number of failed registrations.
- Registration success rate.
- Average registration fitness score.

If PCL exposes reliable internal timing information, optionally record covariance estimation, correspondence search, and optimization times separately.

Otherwise, record these operations collectively as GICP registration time.

Save the individual results of all three runs and their arithmetic mean.

Disable Rerun visualization during benchmark runs to avoid visualization overhead.

Clearly document which operations are included in the total execution time.

## 14. Command-Line Interface

Implement a command-line interface that is consistent with the existing project.

Support arguments similar to:

```
--dataset
--sensor
--start-frame
--end-frame
--mode
--voxel-size
--min-range
--max-range
--max-iterations
--max-correspondence-distance
--covariance-neighbors
--transformation-epsilon
--max-fitness-score
--max-time-gap
--initial-guess
--benchmark
--benchmark-runs
--no-visualization
--save-rrd
--output-dir
--help
```

Use the existing project directory structure to resolve the dataset path automatically when possible.

Do not require me to manually enter the full dataset path every time the executable is launched.

Support processing the entire selected sensor sequence when no frame range is specified.

Also support processing specific inclusive frame ranges, such as frames 20–29 and 120–129, for comparison with previous experiments.

Define frame indices using the timestamp-sorted sequence of the selected sensor, rather than the raw row indices in `records_lidar.txt`.

Use zero-based frame indexing unless the existing project uses a different documented convention.

When comparing against previous camera-based experiments, verify timestamp correspondence rather than assuming that equal frame indices represent identical acquisition times.

## 15. Build, Execution, and Validation

Create an independent `CMakeLists.txt` inside `3_GICP/`.

Use a dedicated executable named:

`lidar_odometry_gicp`

The project should support build commands similar to:

```
cmake -S 3_GICP -B 3_GICP/build -DCMAKE_BUILD_TYPE=Release
cmake --build 3_GICP/build -j
```

Provide example execution commands for:

- Default GICP execution.
- Selecting `lidar0` or `lidar1`.
- Processing frames 20–29.
- Processing frames 120–129.
- Running accumulated mode.
- Running individual mode.
- Running the three-run benchmark.
- Saving Rerun visualization data.

Do not stop after generating source files.

Build the project and resolve compilation errors using the actual installed libraries.

Perform the following validation tests:

1. Verify that the metadata parser correctly reads the two LiDAR sensor sequences.
2. Verify that all selected PCD paths are resolved correctly.
3. Verify the point cloud coordinate system and units.
4. Register two identical point clouds and confirm that the estimated transformation is approximately identity.
5. Register synthetic point clouds with a known rigid transformation and verify the estimated R and t.
6. Verify that pose accumulation uses the correct transformation direction.
7. Verify that reference poses are inverted and normalized correctly.
8. Run GICP on actual consecutive dataset frames.
9. Run a short accumulated trajectory experiment.
10. Verify CSV output and Rerun visualization.
11. Verify that registration failures and large timestamp gaps are handled correctly.

If a required dependency is missing, identify it and provide the appropriate installation instructions. Do not modify the existing project's dependencies without justification.

## 16. Code Quality and Documentation

Keep the implementation modular, readable, and suitable for research and educational purposes.

Use descriptive function names and variable names.

Add comments explaining:

- Source and target point cloud selection.
- Point cloud preprocessing.
- GICP configuration and execution.
- Covariance-weighted registration.
- Transformation direction.
- Pose accumulation.
- Reference trajectory normalization.
- Registration failure handling.

Keep the implementation sufficiently extensible so that additional registration methods, such as standard ICP, Point-to-Plane ICP, VGICP, and NDT, can be added in separate projects later.

Create a README.md explaining the project structure, dependencies, build instructions, execution examples, parameter definitions, transformation conventions, CSV formats, and evaluation methods.

## 17. Final Report

After completing the implementation, provide a concise report containing:

- Newly created files and directories.
- Selected libraries and their versions.
- Dataset structure and PCD coordinate properties.
- GICP parameter values and their meanings.
- Build and execution commands.
- Validation test results.
- Registration results for the tested dataset frames.
- Known limitations or unresolved issues.

Do not fabricate successful test results.

Prioritize correctness, reproducibility, and clear coordinate transformation conventions over premature performance optimization.