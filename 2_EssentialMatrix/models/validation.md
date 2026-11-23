# Local C++ validation

Validated on the existing Pixi OpenCV **5.1.0**, CPU/default OpenCV DNN engine. CMake found `features`, `geometry`, and `dnn`. No OpenCV rebuild, reinstall, or Python inference runtime was used.

The `opencv_api_probe` target includes `<opencv2/features.hpp>`, takes volatile pointers to the three native factory functions, and links successfully. Output: `5.1.0: ALIKED=1 DISK=1 LightGlue=1`.

All four downloaded model checksums match OpenCV's official model download list. See `signatures.json` for actual ONNX tensor names, shapes, types and SHA-256 values, and `README.md` for their comparison with the tagged OpenCV implementation and license review.

Real inference used the first 10 images of camera **40029628_02**, timestamps **1575338096779869–1575338114779869**, resolution **2592×2048**. The single executable ran all six configurations for all nine consecutive pairs. All **54 runs succeeded**, with no substituted models or skipped configurations. `validation.csv` contains the complete counts and timings.

| Combination | Compiles/links | Models load | Real extraction + matching | First-pair keypoints | First-pair matches |
|---|---|---|---|---|---|
| SIFT + BF/L2 | Pass | No model required | 9/9 pairs | 2000 / 2000 | 1522 |
| ORB + BF/Hamming | Pass | No model required | 9/9 pairs | 2000 / 2000 | 1783 |
| ALIKED + BF/L2 | Pass | Pass | 9/9 pairs | 1000 / 1000 | 923 |
| DISK + BF/L2 | Pass | Pass | 9/9 pairs | 2000 / 2000 | 1758 |
| ALIKED + LightGlue | Pass | Both pass | 9/9 pairs | 1000 / 1000 | 922 |
| DISK + LightGlue | Pass | Both pass | 9/9 pairs | 2000 / 2000 | 1835 |

The output tree `build/essential_matrix/model_validation/` contains 54 descriptor/match YAML files and 54 match images. The summary has 54 successful rows. All saved match indices were checked against their descriptor row counts; target indices were checked for uniqueness. No geometrical inlier validation or pose accuracy is claimed at this stage.

A final single-pair run after adding descriptor finiteness/type/dimension checks is stored in `build/essential_matrix/model_validation_final/`.

Reproduce from the repository root:

```bash
cmake -S 2_EssentialMatrix -B build/essential_matrix \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$PWD/1_Introduce_Rerun/.pixi/envs/default"
cmake --build build/essential_matrix --parallel
./build/essential_matrix/opencv_api_probe
./build/essential_matrix/visual_odometry ./dataset \
  ./build/essential_matrix/model_validation ./2_EssentialMatrix/models
```
