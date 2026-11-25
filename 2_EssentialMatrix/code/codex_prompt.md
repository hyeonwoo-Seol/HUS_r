# AI 에이전트용 C++ Visual Odometry 재구현 프롬프트

NAVER LABS GangnamStation B2 데이터셋의 단안 카메라 영상으로 Visual Odometry 실험 프로그램을 구현해 줘. 연속 프레임 쌍에서 특징을 추출하고 매칭한 다음 Essential Matrix, 상대 회전, 단위 이동 방향을 추정해. 정답(GT)에서 얻은 카메라 중심 간 이동 거리로 이동 방향의 크기를 정하고, 그 결과를 누적 궤적 또는 쌍별 독립 선분으로 저장하고 Rerun에서 시각화해. 같은 파이프라인으로 여섯 알고리즘 조합의 실행 시간도 비교할 수 있게 해.

## 작업 범위와 빌드

- 프로젝트 루트는 `2_EssentialMatrix/`다. 아래 명세에 따라 `code/`의 C++ 모듈과 `vo_views.rbl`을 구현해. `CMakeLists.txt`, `models/`, `tools/`, `tests/`가 있다면 인터페이스를 유지하고 재사용해. 코드가 없는 작업공간에서도 아래 입력과 출력 계약을 기준으로 구현해.
- Linux에서 C++17과 CMake 3.20 이상을 사용해. 상위 디렉터리의 Pixi 환경을 우선 사용하고, 환경이 준비되어 있다면 기존 패키지를 재사용해. 의존성은 Eigen3, Rerun C++ SDK 0.41 계열, 그리고 `cv::ALIKED`, `cv::DISK`, `cv::LightGlueMatcher`를 제공하는 OpenCV 5.1 계열 빌드다. OpenCV 컴포넌트는 `core`, `imgcodecs`, `imgproc`, `features`, `geometry`, `dnn`이며 특징과 기하 헤더는 `<opencv2/features.hpp>`와 `<opencv2/geometry.hpp>`를 사용해.
- CMake에서 `visual_odometry`에 처리 모듈을 링크하고 `VO_MODELS_DIRECTORY`는 소스의 `models/`, `VO_BLUEPRINT`는 소스의 `code/vo_views.rbl` 절대 경로로 지정해. `opencv_api_probe`는 OpenCV에만 링크하는 별도 실행 파일로 두고, 세 학습형 API의 `create` 오버로드 주소를 참조해 컴파일·링크 여부와 `CV_VERSION`을 확인해.
- C++에서 데이터 로딩, 알고리즘 실행, 결과 기록을 담당해. Python은 기존 모델 준비, Blueprint 생성, 벤치마크 실행·검증 도구에 사용해. 작업 범위는 특징점 매칭 기반 단안 상대 포즈 추정과 GT 보조 스케일을 적용한 실험까지다.

| `code/` 파일 | 공개 인터페이스와 역할 |
| --- | --- |
| `dataset_loader.hpp`, `dataset_loader.cpp` | `kapture::Calibration`, `Pose`, `Frame`, `DatasetLoader`. 보정과 GT를 연결하고 `size()`와 `load_frame(index)`를 제공. `Pose::camera_center()`와 `Frame::grayscale()` 포함. |
| `feature_matching.hpp`, `feature_matching.cpp` | `vo::Features`, `Matches`, `extract_features`, `match_bf`, `match_lightglue`. 특징점, 디스크립터, 원본·모델 좌표, 매칭과 시간 유지. |
| `essential_estimator.hpp`, `essential_estimator.cpp` | `vo::EssentialResult`, `estimate_essential`. 행렬, RANSAC 마스크, 인라이어 수, 정규화 임계값과 실패 이유 반환. |
| `pose_recovery.hpp`, `pose_recovery.cpp` | `vo::RelativePose`, `recover_relative_pose`. 상대 회전, 단위 이동 방향, 전방 점 마스크·수, 시차와 실패 이유 반환. |
| `ground_truth.hpp`, `ground_truth.cpp` | `vo::ScaledTranslation`, `apply_ground_truth_scale`. GT 거리와 유효 플래그, 크기를 적용한 이동, 상태와 이유 반환. |
| `pose_accumulator.hpp`, `pose_accumulator.cpp` | `vo::PoseAccumulator`. GT 초기 포즈를 받고 `advance`, `interrupt`, `valid`, `reason`, `world_to_camera`, `camera_center` 제공. |
| `pose_evaluation.hpp` | 인라인 `vo::evaluate_relative_pose`. 회전 오차와 선택적인 이동 방향 오차를 도 단위로 반환. |
| `rerun_vo_visualizer.hpp`, `rerun_vo_visualizer.cpp` | `vo::RerunVisualizer`. `initial`, `pair`, `failure`로 Rerun에 기록. |
| `visual_odometry_main.cpp` | CLI, 인접 쌍과 조합 순회, 궤적 모드 선택, 예외 처리, 결과 저장과 벤치마크. |
| `opencv_api_probe.cpp` | 학습형 OpenCV API 확인용 `main`. |
| `vo_views.rbl` | 일반 실행에서 읽는 Rerun Blueprint. |

기존 C++ 호출자가 사용하는 필드 이름을 유지해. `Features`에는 `keypoints`, `descriptors`, `extraction_ms`, `matcher_keypoints`, `matcher_image_size`를 두고, `Matches`에는 `correspondences`, `before_filtering`, `matching_ms`를 둬. 기하 단계의 인수 순서는 `estimate_essential(first, second, matches, calibration, pixel_threshold, confidence)`와 `recover_relative_pose(first, second, matches, calibration, essential, min_parallax_degrees)`야. 스케일 단계는 `apply_ground_truth_scale(first_gt, second_gt, relative_pose, stationary_threshold)` 순서로 받아. 각 임계값 인수의 기본값은 아래 단계별 설정을 사용해.

## 1. Kapture 데이터 로딩

- `dataset_root/Mapping_GangnamStation_B2/B2/release/mapping/sensors/`에서 `sensors.txt`, `records_camera.txt`, `trajectories.txt`를 읽고, `records_data/` 아래 이미지 경로를 해석해. 카메라 ID는 `40029628_02`다. 보정 행은 `sensor_id,name,camera,OPENCV,width,height,fx,fy,cx,cy,k1,k2,p1,p2`, 이미지 행은 `timestamp,sensor_id,relative_path`, 포즈 행은 `timestamp,sensor_id,qw,qx,qy,qz,tx,ty,tz` 순서다.
- CSV의 빈 줄·`#` 주석을 건너뛰고, 공백, 인용 필드의 쉼표와 이중 따옴표를 처리해. 읽기 오류는 파일과 행 번호로 진단할 수 있게 해. 카메라 모델·필드 수, 양의 해상도와 초점거리, 수치의 유한성, 중복 타임스탬프, 상대 이미지 경로, 파일 존재 여부를 검사해. 이미지 경로는 `records_data/` 기준으로 처리하고 절대 경로와 `..` 구성요소를 거부해.
- 카메라 기록을 `int64_t` 타임스탬프로 시간순 정렬해. 처음부터 선택 구간까지 같은 세션 경로에 속하고 인접 간격이 `2,000,000`µs인지 확인해. 첫 세션에서 0부터 세는 인덱스 `20`~`29`의 10장을 선택해. `DatasetLoader::start_frame_index`로 시작값을 관리해. GT는 같은 카메라 ID와 정확히 일치하는 타임스탬프로 연결하고 누락을 오류로 처리해.
- 쿼터니언은 `(w,x,y,z)` 순서다. 단위 길이 오차가 `1e-5` 이내인지 확인하고 정규화 후 회전으로 변환해. 회전의 직교성과 `det(R)=+1`을 검증해. Kapture 포즈 규약은 `p_camera = R_cw * p_world + t_cw`이고 월드 좌표의 카메라 중심은 `C_w = -R_cw.transpose() * t_cw`야.
- `load_frame(index)`는 선택 구간의 상대 인덱스를 받고, BGR 이미지를 요청 시 디코딩해 보정 해상도와 일치하는지 확인해. 프레임에는 타임스탬프, 원본 경로, 보정, GT와 BGR을 보관해. 메인 루프에서 한 번에 인접한 두 장을 사용하고 다음 쌍에서는 이전의 둘째 프레임을 재사용해.

## 2. 특징점과 대응점

- 일반 실행에서 `SIFT_BF`, `ORB_BF`, `ALIKED_BF`, `DISK_BF`, `ALIKED_LightGlue`, `DISK_LightGlue` 순서로 각 쌍을 처리해. 메인은 추출기 호출에 `max_features=1000`을 명시적으로 전달하고, `extract_features` 공개 함수의 기본 인수는 `2000`으로 둬. 선택한 ALIKED ONNX 자체의 출력 한도는 1,000점이다.
- SIFT와 ORB는 BGR을 회색조로 바꿔 `detectAndCompute`를 호출해. ALIKED는 `aliked-n16rot-top1k-640.onnx`, DISK는 `disk.onnx`를 로드해. DISK에는 특징 수 상한, 임계값 `0.0`, 입력 크기 `640×640`을 전달해.
- 학습형 추출에는 원본 비율로 리사이즈한 BGR 영상을 `640×640` 중앙에 놓고 나머지를 0으로 채워. 특징점에서 패딩 오프셋을 빼고 실제로 반올림된 리사이즈 폭과 높이로 축별 역변환해. 원본 영역 밖의 패딩점은 대응 디스크립터 행과 함께 제거해. LightGlue용 모델 좌표와 모델 입력 크기도 같은 인덱스 순서로 보존해. 원본 좌표는 기하 계산과 이미지 출력에 사용해. 특징점·디스크립터 행의 개수와 유한성을 검증하고, 학습형 디스크립터는 128차원 `CV_32F`로 확인해.
- BF는 SIFT·ALIKED·DISK에 L2, ORB에 Hamming을 사용해. `knnMatch(k=2)` 후 `d0 < 0.75 * d1`을 통과한 대응을 거리순으로 정렬하고, 동일 `trainIdx`에는 거리가 가장 작은 대응 하나만 남겨. 필터 전 수는 최근접 후보가 존재한 쿼리 수야. 특징이 없거나 둘째 이미지의 디스크립터가 두 개 미만이면 빈 결과를 반환해. 디스크립터 타입·차원과 매칭 인덱스·거리도 검증해.
- LightGlue는 조합에 맞는 `aliked_lightglue.onnx` 또는 `disk_lightglue.onnx`, `cv::LG_ALIKED` 또는 `cv::LG_DISK`, 신뢰도 `0.2`를 사용해. `setImagePairInfo`에 패딩된 모델 입력 좌표와 크기를 넘긴 뒤 `match`를 호출해. API가 이미 신뢰도 필터를 적용하므로 반환된 매칭 수를 필터 전후에 모두 기록해. LightGlue의 `DMatch.distance`는 `1 - 신뢰도`야. 지원되지 않는 메서드나 실패한 모델은 이유를 기록해.
- `Features::extraction_ms`는 `detectAndCompute` 구간을 측정하고, `Matches::matching_ms`는 BF의 매칭과 후처리 또는 LightGlue의 `match` 구간을 측정해. 벤치마크용으로 쓰는 함수 전체 시간은 별도로 측정해.

## 3. Essential Matrix와 상대 포즈

1. `estimate_essential`에서 대응점 8개 이상과 유효한 인덱스·좌표·설정을 요구해. `fx,fy,cx,cy`로 만든 `K`와 `[k1,k2,p1,p2]`를 사용해 `undistortPoints`로 두 영상의 원본 픽셀을 정규 카메라 좌표로 바꿔. `findEssentialMat`에 초점거리 `1.0`, 주점 `(0,0)`, `RANSAC`, 신뢰도 `0.999`, 최대 1,000회, 정규화 임계값 `pixel_threshold / ((fx + fy) / 2)`를 사용해. 기본 픽셀 임계값은 `1.0`이고 호출 직전 RNG 시드는 `42`야.
2. 유한하고 크기가 0에 가깝지 않은 단일 `3×3` 행렬, 전체 대응점 순서와 일치하는 `CV_8U` 마스크, 5개 이상의 RANSAC 인라이어가 필요해. 실패 시 이유를 남기고 행렬과 마스크는 비우고 인라이어 수는 0으로 둬.
3. `recover_relative_pose`는 같은 정규 좌표와 복사한 RANSAC 마스크를 `recoverPose`에 넘겨. 결과는 `p_next = R_relative * p_current + t_unit` 규약을 따르고, 원본 RANSAC 마스크와 cheirality 마스크를 각각 보존해. 전방 점은 8개 이상이면서 RANSAC 인라이어의 절반 이상이어야 해. `R`의 직교성·행렬식과 `t_unit`의 유한성·길이 1을 `1e-6` 허용치로 검증하고, 성공 결과의 회전과 이동은 `CV_64F`로 반환해.
4. 전방 점마다 첫 광선 `(x1,y1,1)`과 둘째 광선을 `R_relative.transpose()`로 되돌린 벡터 간 각도를 구해. 각도들을 정렬했을 때 인덱스 `count/2`에 해당하는 값을 시차 중앙값으로 사용해. 기본 기준 `0.1°` 미만은 `insufficient parallax`로 실패 처리해. 실패 시 회전, 이동, cheirality 마스크를 비우고 인라이어 수는 0으로 두되 계산한 시차는 진단에 남겨.

## 4. GT 스케일과 카메라 궤적

- 두 GT 포즈를 검증하고 `s = ||C_gt_next - C_gt_current||`를 구해. 유효한 거리는 `scale_valid`로 표시하며, 포즈 복원이 실패해도 거리를 보존하고 `pose_unavailable`로 기록해. 그다음 `s <= 1e-9`이면 `stationary`로 처리해. 비유한 데이터나 잘못된 단위 이동은 `invalid_input`이다. 상태가 `ok`일 때만 `t_scaled = s * t_unit`을 제공해. 정답 상대 회전과 이동 방향의 용도는 평가이고, 상대 포즈 추정은 영상 대응점과 보정값을 사용해. 거리는 데이터셋 좌표 단위로 보고해.
- `visual_odometry_main.cpp`의 `kTrajectoryMode`를 빌드 시 선택하는 `"accumulated"`(기본값)와 `"individual"`로 둬. 변환은 열벡터 기준으로 `T_cw_next = T_relative * T_cw_current` 순서로 왼쪽에서 곱해. `T_relative`는 추정 회전과 크기를 적용한 이동으로 만든 4×4 동차 변환이야.
- `accumulated`는 조합마다 첫 프레임의 GT 포즈로 한 번 초기화하고, 유효한 전이만 차례로 합성해. 첫 실패에서 `transition_failed`와 최초 이유를 기록하고 다음 행들은 `blocked`로 남겨. 해당 조합의 이후 쌍도 특징 매칭과 상대 포즈 계산을 계속하되 누적 상태는 실패로 유지해. 다른 조합의 궤적은 독립적으로 진행해.
- `individual`은 각 쌍의 첫 GT 포즈로 새 누적기를 만들고 유효한 전이로 끝 포즈를 구해. 성공 시 GT 시작 중심에서 추정 끝 중심까지 선분을 그려. 실패한 쌍의 추정 끝점은 빈 값으로 기록하고, 이후 쌍은 독립적으로 처리해.
- 평가용 GT 상대 변환은 `R_gt = R_cw_next * R_cw_current.transpose()`, `t_gt = t_cw_next - R_gt * t_cw_current`야. 회전 오차는 `acos(clamp((trace(R_est * R_gt.transpose()) - 1) / 2, -1, 1))`, 이동 방향 오차는 `acos(clamp(t_unit.dot(normalize(t_gt)), -1, 1))`를 도 단위로 바꿔서 기록해. `||t_gt|| <= 1e-9`이면 이동 방향 오차는 미정으로 둬. `individual`의 끝점 오차는 추정 끝 중심과 GT 끝 중심 간 거리야.

## 5. 실행 인터페이스와 일반 결과

```text
visual_odometry [dataset_root] [output_directory] [models_directory] [pair_count] [recording.rrd|--viewer|--benchmark] [configuration] [warmup_passes] [repetitions]
```

- 기본값은 `../dataset`, `vo_results`, `VO_MODELS_DIRECTORY`, 9쌍, 결과 디렉터리의 `visual_odometry.rrd`야. 쌍 수는 `1..9`이고, `pair=0`은 원본 프레임 `20→21`이야. 상대 경로는 실행한 디렉터리 기준으로 해석해. 뒤의 조합·워밍업·반복 인수는 `--benchmark`에서만 허용해.
- `--viewer`는 Rerun Viewer에 직접 기록하고, 파일 경로를 전달하면 `.rrd`로 저장해. `individual` 결과는 지정 출력 디렉터리의 `individual/`에 쓰고, 명시한 별도 기록 경로 역시 부모 경로의 `individual/`에 같은 파일명으로 저장해.
- 조합과 쌍마다 `<configuration>_pair_<pair>.yml.gz`와 동일한 이름의 `.jpg`를 생성해. `.jpg`는 원본 좌표 기반 `drawMatches` 결과야. YAML은 OpenCV `FileStorage`로 작성하고 키는 아래 이름을 유지해. `matches`는 `{query_index, train_index, distance}` 항목의 배열이야. `timestamp_*`는 64비트 정밀도를 위해 십진 문자열로 저장하고, `gt_scale`은 유효할 때만 기록해.

```text
timestamp_first timestamp_second image_first image_second
keypoints_first keypoints_second descriptors_first descriptors_second matches
essential_status essential_reason essential_matrix inlier_mask inlier_count ransac_threshold_normalized
pose_status pose_reason relative_rotation translation_direction cheirality_mask cheirality_inliers median_parallax_degrees
scale_status scale_reason gt_scale_valid gt_scale scaled_translation
```

- 아래 파일마다 제시한 열 이름과 순서를 유지해. 쉼표나 따옴표가 든 사유는 CSV 규칙대로 인용하고 미정 수치는 빈 필드로 둬. `summary.csv`의 `status`는 처리 예외 유무를 `ok`/`error`로 기록하고, 기하 계산의 성공과 실패는 `essential_status`, `pose_status`, `scale_status`에 기록해. 조합별 처리 예외는 기록 후 다음 조합·쌍을 처리하고 종료 상태에 반영해. 입력 또는 필수 출력 오류도 0이 아닌 상태로 반환해.

`summary.csv`

```csv
pair,first_timestamp,second_timestamp,extractor,matcher,status,keypoints_first,keypoints_second,matches_before,matches_after,extract_first_ms,extract_second_ms,match_ms,essential_status,inliers,inlier_ratio,essential_reason,pose_status,pose_inliers,median_parallax_degrees,pose_reason,scale_status,gt_scale,scale_reason,reason
```

`<configuration>_trajectory.csv`는 `initial` 행에 첫 GT 포즈를 기록해. 이후 `ok`는 추정 중심과 월드→카메라 변환의 3×4 행을 포함하고, `transition_failed`와 `blocked`는 해당 수치 필드가 비어 있어야 해.

```csv
frame_index,timestamp,status,reason,center_x,center_y,center_z,r00,r01,r02,tx,r10,r11,r12,ty,r20,r21,r22,tz
```

`<configuration>_individual_segments.csv`

```csv
start_frame_index,end_frame_index,start_timestamp,end_timestamp,extractor,matcher,pose_status,segment_status,reason,gt_start_x,gt_start_y,gt_start_z,gt_end_x,gt_end_y,gt_end_z,estimated_end_x,estimated_end_y,estimated_end_z,gt_scale,relative_rotation_error_degrees,relative_translation_direction_error_degrees,gt_anchored_endpoint_error
```

`performance_pairs.csv`

```csv
pair,extractor,matcher,status,extract_first_ms,extract_second_ms,match_ms,essential_ms,pose_ms,scale_ms,accumulation_ms,total_algorithm_ms
```

`performance_summary.csv`는 일반 실행에서 조합별 한 행을 기록해. CPU 명령어 수와 FLOPs는 `unavailable`로 두고 `measurement_method`에는 `steady_clock`, `measurement_scope`에는 `algorithm calls including model initialization; excluding image loading and output`을 써.

```csv
extractor,matcher,processed_pairs,successful_pairs,failed_pairs,total_algorithm_ms,average_algorithm_ms,cpu_instructions,flops,measurement_method,measurement_scope
```

## 6. Rerun 기록과 Blueprint

- `essential_matrix_vo` RecordingStream을 만들고 `VO_BLUEPRINT`의 파일을 기록 스트림에 로드해. `tools/generate_blueprint.py`가 있으면 재사용하고, 파일이 없는 환경이라면 Rerun Python SDK의 `rerun.blueprint`로 아래 배치를 만들어 `code/vo_views.rbl`에 저장해. 조합당 탭 하나를 두고 왼쪽은 3D `vo/<configuration>/world`, 오른쪽 위는 2D `vo/<configuration>/matches`, 오른쪽 아래는 텍스트 `vo/<configuration>/info`를 보여줘.
- `frame_index` 시퀀스 타임라인에 선택 구간의 원본 프레임 인덱스를 기록해. 시작 프레임은 20이고, 시각 21은 `20→21`의 매칭과 끝 프레임의 카메라 포즈를 보여줘. GT는 청록색, 추정은 주황색으로 표시하고 카메라 중심과 월드 좌표계의 축 방향 `R_cw.transpose()`를 함께 표시해. `world/gt/trajectory`와 `world/estimated/trajectory`에는 궤적을, `world/estimated/segments/<end_frame_index>`에는 개별 선분을 기록해.
- 두 원본 이미지를 가로로 붙여 JPEG로 기록해. RANSAC 인라이어는 초록, 탈락점은 빨강, 판정할 수 없는 대응은 노랑으로 그려. 정보 뷰에는 조합, 카메라 ID, 프레임·타임스탬프, 특징점·매칭 수, 인라이어 수와 비율, 포즈·스케일·궤적 상태와 이유, 이동 방향, GT 크기, 시차, 각도 오차를 표시해. 개별 모드에서 유효하면 GT 시작·끝점, 추정 끝점, 끝점 오차도 보여줘.
- 실패 프레임에서 현재 추정 카메라 엔티티를 지우고, 처리 예외로 매칭을 얻지 못했으면 매칭 뷰도 지워. GT 궤적은 계속 갱신하고 이전 성공 선분은 유지해.

## 7. 반복 벤치마크

- `--benchmark`에는 여섯 조합 중 하나가 필수야. 기본 워밍업은 전체 쌍 1회, 측정은 전체 쌍 10회야. 워밍업은 0 이상, 반복은 1 이상이고 각각 최대 100,000회로 제한해. 각 패스는 같은 프레임 순서, 첫 프레임 기준 누적 상태와 동일한 OpenCV RNG 상태에서 시작해. 워밍업의 시간과 성공 수는 결과 집계에서 제외해.
- `steady_clock`으로 두 이미지의 특징 추출을 각각, 그리고 매칭, Essential Matrix 추정, 포즈 복원, GT 스케일 적용, 포즈 전이를 ms 단위로 측정해. 추출기·매처 생성, 모델 로딩과 전후처리는 해당 함수 전체 시간에 포함해. `total_algorithm_ms`는 전체 처리 구간을 직접 측정하며 어느 모드에서든 이미지 디코딩과 출력은 측정 구간에서 제외해. 실행된 실패 단계의 시간은 포함하고 건너뛴 단계는 `0`으로 기록해. 성능 CSV의 `status=ok`는 상대 포즈 복원과 포즈 전이가 둘 다 성공한 경우야.
- 벤치마크 결과는 성능 CSV 네 개로 구성해. `summary.csv`, 매칭 이미지, YAML, 궤적·선분 CSV, Rerun 기록 생성을 생략해. 성능 CSV가 하나라도 이미 있는 출력 디렉터리는 거부해. `performance_pairs.csv`는 일반 실행 헤더 맨 앞에 `repetition`을 추가하고 측정 반복을 0부터 번호 매겨. `performance_repetitions.csv`는 반복별로 쌍별 시간의 합과 처리 수를 기록해. `performance_summary.csv`는 단계마다 반복 합계의 평균·중앙값·최소·최대·모집단 표준편차를 기록해. `initialization_ms`는 데이터셋 생성부터 첫 프레임 로드와 트랙 초기화까지의 별도 측정값이야.

`performance_repetitions.csv`

```csv
repetition,extractor,matcher,processed_pairs,successful_pairs,failed_pairs,extract_first_ms,extract_second_ms,match_ms,essential_ms,pose_ms,scale_ms,accumulation_ms,total_algorithm_ms
```

벤치마크용 `performance_summary.csv`의 `stage`는 `performance_repetitions.csv`에서 `extract_first_ms`부터 `total_algorithm_ms`까지의 8개 시간 열 이름이야.

```csv
extractor,matcher,stage,repetitions,mean_ms,median_ms,min_ms,max_ms,stddev_ms
```

`initialization.csv`

```csv
extractor,matcher,initialization_ms,warmup_passes,repetitions
```

## 완료 확인

1. 프로젝트 루트의 새 빌드 디렉터리에서 아래처럼 Release 빌드, CTest와 API probe를 실행해. API probe에서 ALIKED, DISK, LightGlue가 모두 `1`이어야 해. 기존 `essential_test`, `ground_truth_test`, `pose_accumulator_test`로 합성 대응점, 부족한 대응점과 작은 시차, GT 거리·정지·포즈 실패, 변환 곱 순서와 누적 실패 상태를 확인해.

   ```bash
   pixi run cmake -S . -B build-repro -DCMAKE_BUILD_TYPE=Release
   pixi run cmake --build build-repro --parallel
   pixi run ctest --test-dir build-repro --output-on-failure
   pixi run ./build-repro/opencv_api_probe
   ```

2. 데이터와 모델을 사용할 수 있으면 새 출력 디렉터리에서 일반 실행 한 쌍과 `ORB_BF` 반복 벤치마크를 확인해. 모델 준비가 필요하면 `tools/download_models.py`를, Blueprint 파일이 필요하면 `tools/generate_blueprint.py`를 사용해. `normal` 및 `benchmark` 출력 디렉터리는 새 경로를 사용해.

   ```bash
   pixi run ./build-repro/visual_odometry ../dataset ./vo_smoke/normal ./models 1
   pixi run ./build-repro/visual_odometry ../dataset ./vo_smoke/benchmark ./models 1 --benchmark ORB_BF 0 2
   pixi run python tests/benchmark_results_test.py ./vo_smoke/benchmark
   ```

3. 일반 결과의 여섯 조합, 원본 프레임 인덱스, YAML 마스크 길이, Rerun 탭과 실패 표시를 확인해. `individual`도 별도 빌드로 확인하고, 그 모드의 입출력 경로와 선분 CSV가 올바른지 확인한 후 기본 소스 설정을 `accumulated`로 되돌려. 여러 조합의 반복 측정은 `tools/benchmark.py`로 조합마다 별도 프로세스에서 실행하고, 생성된 `run_*` 디렉터리를 `tests/benchmark_results_test.py`로 검증해. 실행 결과와 데이터·모델·환경이 없어 확인이 남은 항목을 최종 답변에 적어 줘.
