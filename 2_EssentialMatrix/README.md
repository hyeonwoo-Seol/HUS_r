# Visual Odometry: 데이터셋 로딩과 특징점 매칭

하나의 `visual_odometry` 실행 파일이 카메라 `40029628_02`의 첫 번째 세션에서 연속 10프레임을 처리합니다. 0부터 세는 시작 번호는 [dataset_loader.hpp](code/dataset_loader.hpp)의 `start_frame_index`에서 바꿀 수 있습니다. 연속된 9개 프레임 쌍마다 SIFT + BF/L2, ORB + BF/Hamming, ALIKED + BF/L2, DISK + BF/L2, ALIKED + LightGlue, DISK + LightGlue 순서로 실행합니다. Ground Truth와 카메라 보정 정보도 읽습니다. 매칭 결과에서 Essential Matrix와 상대 회전 및 이동 방향을 추정합니다.

설치된 Pixi OpenCV 5.1.0은 `<opencv2/features.hpp>`에서 세 학습 기반 API를 모두 제공합니다. CMake는 `core`, `imgcodecs`, `imgproc`, `features`, `geometry`, `dnn` 모듈을 사용합니다. OpenCV를 다시 설치할 필요는 없습니다.

## Pixi로 빌드와 실행

아래 명령은 `2_EssentialMatrix/` 디렉터리를 현재 작업 디렉터리로 사용합니다. 상위 디렉터리의 `pixi.toml`과 `pixi.lock`이 Pixi 환경을 정의하며, 현재 설정은 Linux `linux-64`용입니다. Pixi 외에 CMake와 C++17 컴파일러가 필요합니다. `pixi run`은 상위 디렉터리에서 매니페스트를 찾아 해당 환경에서 명령을 실행합니다. 최초 설치와 모델 다운로드에는 네트워크 연결이 필요합니다.

```bash
# 2_EssentialMatrix/에서 실행
# pixi.toml과 pixi.lock을 바탕으로 필요한 패키지와 Pixi 환경을 설치합니다.
pixi install

# ALIKED, DISK와 LightGlue 모델을 models/에 다운로드하고 체크섬을 검증합니다.
pixi run python tools/download_models.py

# 현재 디렉터리(-S .)를 소스로 하여 build/(-B build)에 Release 빌드를 설정합니다.
pixi run cmake -S . -B build -DCMAKE_BUILD_TYPE=Release

# build/에 설정된 실행 파일과 테스트를 병렬로 컴파일합니다.
pixi run cmake --build build --parallel

# build/의 테스트를 실행하고 실패한 테스트의 출력을 표시합니다.
pixi run ctest --test-dir build --output-on-failure

# 설치된 OpenCV에서 ALIKED, DISK, LightGlue API를 사용할 수 있는지 확인합니다.
pixi run ./build/opencv_api_probe

# ../dataset의 프레임 쌍 1개를 ./models의 모델로 처리하고 ./vo_results에 저장합니다.
pixi run ./build/visual_odometry ../dataset ./vo_results ./models 1
```

마지막 명령은 프레임 쌍 하나를 처리하는 예제입니다. 전체 9쌍을 처리하려면 `1`을 `9`로 바꾸세요. `visual_odometry_main.cpp`를 직접 실행하는 것이 아니라 CMake가 다른 소스 및 라이브러리와 함께 `build/visual_odometry`로 컴파일합니다. 이후 소스를 수정했다면 `pixi run cmake --build build --parallel`로 다시 빌드합니다. `pixi shell`로 환경을 활성화한 경우에는 그 셸에서 각 명령의 `pixi run`을 생략할 수 있습니다.

데이터셋은 별도로 준비하여 `../dataset/Mapping_GangnamStation_B2/B2/release/mapping/sensors/` 아래에 `sensors.txt`(카메라 보정), `records_camera.txt`(타임스탬프와 이미지 경로), `trajectories.txt`(GT 포즈), `records_data/`(목록이 가리키는 이미지)를 배치합니다. 모델 다운로드 스크립트는 `models/`에 ALIKED, DISK와 두 LightGlue ONNX 파일을 받습니다. 데이터와 모델 경로는 실제 배치에 맞게 바꾸세요.

실행 형식은 다음과 같습니다. 대괄호는 생략 가능한 위치 인수를 뜻하며, 뒤 인수를 지정하려면 앞 인수도 순서대로 지정해야 합니다. 상대 경로는 **명령을 실행하는 현재 디렉터리** 기준입니다.

```text
visual_odometry [dataset_root] [output_directory] [models_directory] [pair_count] [recording.rrd|--viewer|--benchmark] [조합]
```

| 인수 | 기본값 및 규칙 |
|---|---|
| `dataset_root` | `../dataset` |
| `output_directory` | `vo_results`; 같은 이름의 결과 파일은 덮어씀 |
| `models_directory` | 빌드 시 지정된 소스 디렉터리의 `models/` |
| `pair_count` | `9`; 1~9의 정수 |
| 다섯 번째 인수 | 생략하면 결과 디렉터리에 `visual_odometry.rrd` 저장. 파일 경로, `--viewer`, `--benchmark` 중 하나 지정 |
| `조합` | `--benchmark`에서만 선택 가능. 예: `SIFT_BF`, `ALIKED_LightGlue` |

`--viewer`는 Viewer에 직접 전송하고 `.rrd`를 저장하지 않습니다. `--benchmark`의 동작과 조합 선택은 아래 성능 벤치마크 절을 참고하세요. 시작 프레임과 궤적 모드는 각각 `code/dataset_loader.hpp`와 `code/visual_odometry_main.cpp`의 설정을 수정하고 다시 빌드합니다.

일반 CMake를 사용해도 상위의 `.pixi/envs/default`가 있으면 CMake가 이를 찾습니다. 다른 환경은 `-DCMAKE_PREFIX_PATH=/path/to/environment`로 지정할 수 있습니다.

## 결과

`summary.csv`의 `pair`는 선택된 구간 안의 번호입니다. 예를 들어 시작 인덱스가 20이면 pair 0은 원본 프레임 20과 21의 쌍이며 pair 8은 28과 29의 쌍입니다.


`summary.csv`에는 정수 타임스탬프, 조합별 실행 상태, 특징점 수, 매칭 수, 추출 및 매칭 시간(ms)이 기록됩니다. 성공한 조합마다 원본 이미지 좌표의 특징점, 디스크립터, 매칭 인덱스와 거리, 원본 경로 및 타임스탬프를 담은 `*.yml.gz`와 매칭을 시각화한 `*.jpg`가 저장됩니다. 타임스탬프는 int64 정밀도를 보존하기 위해 문자열로 저장합니다. 실행 실패는 명시적으로 기록하며 다른 알고리즘으로 대체하지 않습니다. 하나라도 실행에 실패하면 프로그램은 0이 아닌 종료 코드를 반환합니다.

SIFT와 ORB는 약 2,000개 특징점을 목표로 합니다. 선택한 ALIKED 모델은 1,000개를 반환하며 DISK는 2,000개로 제한합니다. BF 매칭은 최근접 후보 두 개(`k=2`)에 비율 0.75를 적용하고 대상 특징점당 하나의 매칭을 유지합니다. BF의 필터 전 개수는 최근접 후보가 존재한 쿼리 특징점 수입니다. LightGlue의 신뢰도 임계값은 0.2입니다. 기본 API가 이미 필터링한 결과를 반환하므로 요약의 필터 전후 개수는 모두 반환된 매칭 수입니다. LightGlue의 `DMatch` 거리는 디스크립터 거리가 아니라 `1 - 신뢰도`입니다. 시간 측정에서 모델 로딩과 이미지 전처리는 제외되며, 매칭 시간에는 매칭 필터링이 포함됩니다.

이미지는 순차적으로 디코딩하여 한 번에 한 쌍만 유지합니다. 학습 모델 입력은 레터박스 패딩으로 이미지 비율을 유지하고, 특징점 좌표는 원본 이미지 기준으로 변환합니다. 원본 BGR 이미지와 메타데이터도 사용할 수 있습니다. 타임스탬프와 Ground Truth는 정확히 일치하는 값으로 연결하며, 세션의 연속성과 2,000,000µs 간격을 확인합니다. Ground Truth는 월드 → 카메라 변환이며 실제 거리 단위는 아직 확인되지 않았습니다.

[모델 출처, 라이선스와 검증한 인터페이스](models/README.md) · [추론 검증 결과](models/validation.md)

## Essential Matrix 추정

매칭된 원본 픽셀 좌표를 카메라 내부 파라미터와 왜곡 계수로 보정한 정규 카메라 좌표로 변환합니다. 초점거리 1, 주점 (0,0)을 사용하는 `findEssentialMat`에 RANSAC 신뢰도 0.999, 최대 1,000회 반복과 1픽셀에 해당하는 임계값 `1 / ((fx + fy) / 2)`를 적용합니다. 모든 조합에 같은 설정과 난수 시드 42를 사용합니다. 추정 함수의 임계값과 신뢰도 인수를 변경할 수 있습니다.

대응점이 8개 미만이거나 계산 결과가 유효하지 않은 경우 실패 사유를 기록합니다. `summary.csv`의 `essential_status`, `inliers`, `inlier_ratio`, `essential_reason`을 확인하세요. YAML의 `essential_matrix`와 `inlier_mask`에는 결과 행렬과 매칭 순서에 대응하는 RANSAC 마스크가 저장됩니다. 실패 시 행렬과 마스크는 비어 있습니다. Essential Matrix 추정 성공은 상대 포즈가 유효하거나 충분한 시차가 존재한다는 보장은 아닙니다.

합성 대응점과 부족한 대응점 처리는 `ctest --test-dir build/essential_matrix --output-on-failure`로 확인할 수 있습니다.

## 상대 포즈 복원

Stage 4에서 추정한 행렬과 RANSAC 인라이어 마스크로 `recoverPose`를 호출합니다. 좌표계는 `p_{c(k+1)} = R p_{c(k)} + t`이며 `t`는 크기가 1인 이동 방향입니다. 단안 영상만으로 이동 크기는 결정되지 않으며 Ground Truth는 포즈 보정에 사용하지 않습니다.

전방 점 검사(cheirality)를 통과한 점이 8개 이상이면서 RANSAC 인라이어의 절반 이상이어야 합니다. 회전 행렬의 직교성과 행렬식, 이동 벡터의 유한성과 단위 길이를 검사합니다. 또한 회전을 제거한 두 관측 광선 사이의 시차 중앙값이 0.1도 미만이면 실패로 처리합니다. 이 값은 `recover_relative_pose` 함수 인수로 변경할 수 있는 경험적 기준이며 모든 퇴화를 판별하지는 못합니다. 실패한 결과의 회전, 이동과 cheirality 마스크는 비웁니다.

YAML의 `relative_rotation`, `translation_direction`, `cheirality_mask`, `pose_status`, `pose_reason`, `cheirality_inliers`, `median_parallax_degrees`에 결과를 기록합니다. 마스크는 기존 매칭 순서와 일치하며 RANSAC과 전방 점 검사를 모두 통과한 점을 나타냅니다. `summary.csv`에도 성공 상태, 전방 점 수, 시차 중앙값과 실패 이유가 포함됩니다.

## Ground Truth 기반 이동 크기 적용

이 단계는 단안 VO가 스스로 절대 크기를 복원하는 것이 아니라, Ground Truth의 프레임 간 이동 거리를 이용하는 **GT 보조 실험**입니다. Kapture 포즈가 월드 → 카메라 변환이므로 카메라 중심을 `C_w = -R_cwᵀ t_cw`로 구하고 두 프레임 중심 사이의 유클리드 거리를 계산합니다. 이 거리만 Stage 5의 단위 이동 방향에 곱합니다. GT의 회전과 이동 방향으로 추정값을 수정하거나 궤적을 보정하지 않습니다. 좌표의 실제 거리 단위는 확인되지 않았습니다.

`summary.csv`에는 `scale_status`, `gt_scale`, `scale_reason`이 추가됩니다. YAML에는 `gt_scale_valid`, `gt_scale`, `scaled_translation`, 상태와 이유가 기록됩니다. 상대 포즈 복원이 실패하면 GT 거리는 계산할 수 있어도 이동 벡터는 생성하지 않으며 `pose_unavailable`로 기록합니다. GT 이동이 `1e-9` 이하이면 `stationary`로 처리하고 이동 방향을 만들어내지 않습니다. 임계값은 `apply_ground_truth_scale`의 인수로 바꿀 수 있으며, 단위가 확인되지 않았으므로 데이터의 좌표 단위로 해석해야 합니다. 상대 포즈 자체가 실패한 경우에는 그 실패가 우선 표시됩니다. 비유한 값이나 유효하지 않은 회전·이동 방향도 실패로 처리합니다.

## 추정 카메라 포즈 표시 모드

[visual_odometry_main.cpp](code/visual_odometry_main.cpp) 상단의 `kTrajectoryMode`를 `"accumulated"`(기본값) 또는 `"individual"`로 바꾸고 다시 빌드합니다. 두 모드는 같은 특징점, 매칭, Essential Matrix, 상대 포즈 및 GT 이동 크기를 사용합니다.

### `accumulated`

각 특징점·매칭 조합은 서로 독립적인 궤적을 가집니다. 첫 프레임에서만 GT의 월드→카메라 포즈로 초기화합니다. 그 뒤 각 상대 회전과 GT 거리로 크기를 적용한 이동을 `T_{c(k+1),w} = T_{c(k+1),c(k)} T_{c(k),w}` 순서로 왼쪽에서 곱합니다. 월드 좌표의 추정 카메라 중심은 누적된 회전과 이동에서 `-R_cwᵀ t_cw`로 계산합니다. 매 프레임 GT 포즈로 재초기화하거나 드리프트를 보정하지 않습니다.

각 조합의 `*_trajectory.csv`는 원본 프레임 인덱스, 정수 타임스탬프, 상태와 이유, 월드 좌표의 카메라 중심 및 누적 월드→카메라 변환의 위쪽 3×4 행렬을 저장합니다. `initial`은 최초 GT 정렬, `ok`는 누적 성공입니다. 전이가 실패하면 해당 프레임은 `transition_failed`, 이후 프레임은 `blocked`로 기록하고 중심과 행렬은 비워 둡니다. 정지 상태를 비롯해 크기가 적용된 상대 이동을 얻지 못한 경우도 전이 실패로 처리합니다. 이후 개별 프레임 쌍의 추정은 계속 계산하지만 실패한 궤적을 GT로 복구하지 않습니다. 거리 단위는 확인되지 않았습니다.

### `individual`

각 쌍의 첫 프레임 GT 포즈에 추정 상대 변환을 왼쪽에서 곱합니다. 즉 `T_individual = T_relative_est * T_start_GT`이며, 상대 변환의 이동 벡터 크기는 기존과 동일하게 GT 중심 간 거리를 사용합니다. Rerun은 GT 시작점에서 추정 끝점까지 독립된 선분을 그립니다. 실패한 쌍은 건너뛰고, 나중에 성공한 선분도 표시합니다.

각 조합의 `*_individual_segments.csv`는 시작·끝 인덱스와 타임스탬프, 상대 포즈 및 선분의 상태, 실패 이유, 두 GT 중심, 추정 끝점, GT 스케일, 상대 회전·이동 방향 오차, GT로 시작점을 맞춘 끝점 오차를 기록합니다. 실패한 쌍의 추정 끝점과 끝점 오차는 비워 둡니다. 끝점 오차는 매 쌍마다 GT 시작 포즈와 이동 크기를 사용해 계산한 거리입니다. 누적 절대 궤적 오차(ATE)나 장기 드리프트를 측정하지 않습니다.

누적 모드는 지정한 결과 디렉터리에 저장합니다. 개별 모드는 그 아래 `individual/`에 `summary.csv`, 선분 CSV, 매칭 결과 및 기본 기록 파일을 저장합니다.

## Rerun 시각화

Rerun C++ SDK로 여섯 조합을 기록합니다. 각 탭의 왼쪽은 연속 GT 궤적(청록색), 추정 궤적 또는 개별 선분(주황색), 위치와 현재 프레임의 카메라 좌표축입니다. 오른쪽은 두 이미지의 특징점 매칭과 프레임 정보입니다. 매칭 선은 RANSAC 인라이어를 초록색, 탈락점을 빨간색, 행렬 추정 실패로 판정할 수 없는 경우를 노란색으로 표시합니다.

`frame_index`는 원본 프레임 번호입니다. 예를 들어 21에서는 20→21의 매칭과 21번 카메라 포즈를 봅니다. 개별 모드는 성공한 선분마다 끝 프레임에 두 점을 기록하므로, 선택한 프레임까지의 성공 선분이 각각 남습니다. 실패 프레임에서는 현재 추정 포즈 표시를 지우고 GT 궤적과 이전 성공 선분은 유지합니다. 처리 오류로 매칭을 생성할 수 없는 경우에는 해당 프레임의 매칭 뷰도 지웁니다.

정보 뷰에는 카메라 ID, 조합 이름, 프레임 쌍과 타임스탬프, 특징점 및 매칭 수, 인라이어 수와 비율, 추정 이동 방향, 적용 GT 크기, 포즈·스케일·궤적 상태, 시차 중앙값이 표시됩니다. 유효한 상대 포즈에는 회전 및 이동 방향 각도 오차도 표시합니다. GT 이동이 거의 없으면 이동 방향 오차는 계산하지 않습니다. 개별 선분에 성공하면 GT 시작점과 끝점, 추정 끝점 및 끝점 오차를 함께 표시합니다.

현재 폴더에서 기본 녹화 파일을 Rerun Viewer로 열 수 있습니다.

```bash
# accumulated
pixi run rerun ./vo_results/visual_odometry.rrd
# individual
pixi run rerun ./vo_results/individual/visual_odometry.rrd
```

마지막 인수로 별도의 기록 파일 경로 또는 `--viewer`를 사용할 수 있습니다. `--viewer`는 Rerun으로 직접 전송하며 `.rrd`를 저장하지 않습니다. 개별 모드에서 경로를 지정하면 파일의 부모 디렉터리 아래 `individual/`에 같은 파일명으로 저장합니다.

```bash
pixi run ./build/visual_odometry ../dataset ./vo_results ./models 9 --viewer
pixi run ./build/visual_odometry ../dataset ./vo_results ./models 9 ./vo_results/experiment.rrd
```

### 시각화에 필요한 파일

`code/rerun_vo_visualizer.cpp`에는 `main`이 없으므로 단독으로 실행하지 않습니다. CMake가 이를 `visual_odometry`에 포함하고, 일반 실행에서 이 구성 요소가 Rerun 기록과 Blueprint 로딩을 담당합니다. `--benchmark`에서는 시각화가 생략됩니다.

| 파일 또는 이름 | 역할 및 필요 여부 |
|---|---|
| `code/vo_views.rbl` | **일반 실행에 필요한 입력 Blueprint**. 여섯 조합의 탭과 3D 궤적·2D 매칭·정보 뷰의 배치를 정의합니다. CMake가 빌드 시 소스 위치의 절대 경로를 실행 파일에 지정하고, 실행 시 해당 파일을 읽으므로 이동하거나 삭제하면 로딩이 실패합니다. 프로젝트를 이동했다면 CMake를 다시 설정하고 빌드하세요. |
| `vo_results/visual_odometry.rrd` | 실행 중 생성되는 **기록 데이터**. 포즈, 궤적, 매칭 이미지와 정보를 담으며 이후 Viewer에서 열 수 있습니다. 실행 전에 준비할 필요는 없습니다. `individual` 모드의 기본 경로는 `vo_results/individual/visual_odometry.rrd`입니다. |
| `tools/generate_blueprint.py` | VO의 엔티티 경로에 맞는 `vo_views.rbl`을 생성하는 Python 스크립트. 배치를 수정하거나 파일을 다시 만들 때만 필요합니다. |
| `rrb` | 다른 문서에서 `import rerun.blueprint as rrb`로 쓰는 Python 모듈 별칭입니다. 이 프로젝트 실행에 별도의 `.rrb` 파일은 필요하지 않습니다. |

Blueprint를 변경하려면 `tools/generate_blueprint.py`를 수정한 뒤 **`2_EssentialMatrix/`에서** 다음 명령을 실행합니다. 기존 `code/vo_views.rbl`을 덮어씁니다. 생성된 파일은 다음 일반 실행에서 읽으므로 파일 내용만 바꿨다면 C++ 재빌드는 필요하지 않습니다.

```bash
pixi run python tools/generate_blueprint.py
```

기존 카메라·LiDAR용 Blueprint는 엔티티 경로가 달라 이 VO 전용 배치를 대신하지 않습니다. Python은 Blueprint 생성에 사용하며 VO 계산과 기록은 C++에서 수행합니다.

## 성능 벤치마크

Release 빌드 후 같은 데이터의 각 조합을 별도 프로세스로 실행합니다.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
python3 tools/benchmark.py build/visual_odometry ../dataset ./benchmark_results ./models 1
```

마지막 숫자는 프레임 쌍 수입니다. `benchmark_results/performance_pairs.csv`와 `performance_summary.csv`에 여섯 조합의 결과가 저장됩니다. 각 프로세스는 동일한 프레임을 사용하며 시각화, Rerun, YAML, 이미지 및 궤적 파일 생성을 생략합니다. `build/visual_odometry ../dataset ./benchmark_results ./models 1 --benchmark`로 한 프로세스에서 여섯 조합을 직접 실행할 수도 있습니다. 이 경우 현재 `individual` 모드에서는 CSV가 `benchmark_results/individual/`에 저장됩니다. 단일 조합은 `--benchmark ALIKED_BF`처럼 선택할 수 있습니다. 일반 실행은 기존 파일에 더해 두 성능 CSV를 저장합니다.

시간은 `steady_clock`의 실제 경과 시간(ms)입니다. 각 단계는 함수 전체를 측정하므로 특징 추출의 이미지 전처리·후처리와 추출기 생성, LightGlue 매처 생성과 모델 로딩이 포함됩니다. 전체 시간은 각 단계의 합이 아니라 전체 처리 구간을 직접 측정합니다. 일반 모드에서는 중간의 YAML·이미지 저장과 시각화 구간을 일시 중지하고 다시 측정합니다. 이미지 디코딩, 결과 CSV 기록, Rerun, 평가 오차 계산은 제외합니다. 실패한 단계에서 소비한 시간도 포함합니다. 실행되지 않은 단계의 시간은 0이며, `status=ok`는 상대 포즈 복구와 스케일 적용 후 포즈 전이가 모두 성공한 경우입니다. 누적 모드에서 이전 실패로 궤적이 차단된 전이도 실패입니다. 평균은 성공 여부와 관계없이 시도한 모든 쌍에 대한 평균입니다. 시간은 측정값이며 OS 스케줄링 등의 영향을 받습니다.

Ubuntu의 `perf stat -e instructions`는 각 프로세스 및 상속된 스레드의 하드웨어 명령어 수를 기록합니다. 이 값은 알고리즘 구간만의 값이 아니라 프로그램 시작, 모델 및 이미지 로딩, 초기화, 성능 CSV 기록 등 **전체 프로세스**를 포함합니다. 하드웨어 카운터를 사용할 수 없거나 권한이 없으면 시간 측정은 계속하고 `unavailable`로 기록합니다. perf 카운터는 운영체제 권한과 하드웨어 지원에 의존하며 multiplexing이 발생하면 perf의 보정값일 수 있습니다. [Linux perf 보안 문서](https://docs.kernel.org/admin-guide/perf-security.html)를 참고하세요.

FLOP 수는 모두 `unavailable`입니다. [OpenCV DNN의 `getFLOPS`](https://docs.opencv.org/5.0/main_modules/classcv_1_1dnn_1_1Net.html)는 지정한 입력 형태에 대한 모델 연산량 계산을 제공하지만, 이미지 전처리와 후처리, 전통적인 특징점·매칭 및 RANSAC·포즈 계산을 포함한 실제 전체 파이프라인의 연산량을 제공하지 않습니다. 따라서 이를 실제 전체 FLOP 측정값으로 표시하지 않습니다. CPU 명령어 수에서 FLOP를 추정하지도 않습니다. 반복 벤치마크가 필요하면 출력 디렉터리를 달리하여 여러 번 실행하고 각 실행의 평균을 비교하세요.
