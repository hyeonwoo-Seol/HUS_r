# Kapture 포즈 시각화 C++ 구현 프롬프트

`1_Introduce_Rerun/`의 `code/visualize_kapture_poses.cpp`를 구현하라. 강남역 B2 Kapture 데이터의 카메라 6대와 LiDAR 2대를 Rerun에서 시각화하고, 기존 `code/kapture_views.rbl`의 뷰 배치를 적용하라. `code/visualize_kapture_poses.py`를 동작 참조로 사용하고, `dataset_docs_kr.md`와 `rerun_docs_cpp_kr.md`에서 데이터 형식과 SDK 사용법을 확인하라. 아래 요구사항과 참조 파일을 사용해 C++ 소스가 없는 상태에서도 구현할 수 있어야 한다.

## 빌드와 실행

- 기존 `CMakeLists.txt`의 `visualize_kapture_poses` 타깃을 사용하라. C++17, Rerun C++ SDK 0.41 계열, Eigen3, OpenCV의 `core`, `imgcodecs`, `imgproc`를 사용하라. Pixi 설정과 잠금 파일은 상위 디렉터리에 있다.
- 실행 인터페이스는 `visualize_kapture_poses [dataset_dir] [output.rrd]`로 유지하라. 데이터셋 기본값은 CMake가 전달하는 `KAPTURE_DATASET`이고, 출력 인수를 생략하면 `RecordingStream::spawn()`으로 Viewer를 연다. 출력 경로를 주면 `RecordingStream::save()`로 기록을 저장한다. 종료 전에 `flush_blocking()`을 호출하고 SDK 호출 실패를 처리하라. `--help`에서 사용법을 표시하라.

## 입력과 프레임 선택

- 데이터셋 루트에서 카메라는 `Mapping_GangnamStation_B2/B2/release/mapping/sensors/`, LiDAR는 `LiDAR_GangnamStation_B2/B2/release/mapping_lidar_only/sensors/`를 사용하라. 양쪽의 `trajectories.txt`, 각각의 `records_camera.txt`와 `records_lidar.txt`, 카메라 쪽 `sensors.txt`를 읽어라.
- CSV에서 빈 줄과 `#` 주석을 건너뛰고 인용된 필드를 처리하라. 포즈 행은 `timestamp, sensor_id, qw, qx, qy, qz, tx, ty, tz`이며, 타임스탬프는 마이크로초 단위의 64비트 정수다. 레코드는 `timestamp, sensor_id, path`이며, 경로는 해당 `sensors/records_data/` 기준이다. 카메라 내부 파라미터는 `camera` 유형의 `OPENCV` 행에서 `width, height, fx, fy, cx, cy, k1, k2, p1, p2` 순서로 읽어라.
- 첫 세션의 372개 시점에서 기본 시작 인덱스 `0`, 프레임 수 `372 / 8 = 46`을 사용하라. 카메라와 LiDAR의 고유 시점을 각각 오름차순으로 정렬한 뒤 같은 인덱스끼리 짝짓고, 시간 차이가 `0.1`초를 초과하는 쌍이 있으면 오류를 반환하라. 선택 구간에 카메라 6대와 LiDAR 2대의 포즈와 레코드가 모두 있어야 한다.
- 포즈 중복, 파싱 실패, 유효하지 않은 쿼터니언, 누락된 파일이나 데이터에 대해 어떤 입력에서 실패했는지 출력하고 0이 아닌 코드로 종료하라. CSV 파싱 오류에는 파일명과 줄 번호를 포함하라.

## 좌표 변환과 시각화

1. Kapture의 WXYZ 쿼터니언을 정규화하고 월드 → 센서 변환을 역변환하라. `R_world_from_sensor = R_sensor_from_world.transpose()`이고 센서의 월드 위치는 `-R_world_from_sensor * t`다.
2. PCD는 `DATA binary`와 little-endian `float32` XYZ를 지원하라. 헤더의 `FIELDS`, `SIZE`, `TYPE`, `COUNT`(있을 때), `POINTS`와 데이터 길이를 확인하고 선언된 점 개수만 읽어라. `p_world = R_world_from_sensor * p_lidar + position_lidar`로 변환하라.
3. 카메라와 LiDAR의 궤적과 포즈 원점, 카메라 좌표축, 카메라 `Pinhole`을 정적으로 기록하라. `Pinhole`에는 이미지 해상도, `fx`, `fy`, 보정된 `cx`, `cy`, `RDF` 좌표계, 이미지 평면 거리 `0.5`를 사용하라. Rerun의 3×3 행렬은 열 순서로 전달하라. `frame_index` 시퀀스 타임라인에는 카메라 `Transform3D`, 원본 이미지, LiDAR 좌표축과 현재 점군, 투영 결과, `lidar0` 위의 현재 프레임 라벨을 기록하라.
4. 월드 점을 카메라 좌표계로 옮겨 깊이가 양수이고 좌표가 유한한 점을 투영하라. `project_to_camera()`와 같이 방사 왜곡 `k1`, `k2`와 접선 왜곡 `p1`, `p2`를 적용하고 이미지 경계 안의 실수 픽셀 좌표를 `Points2D`로 기록하라. 픽셀 색상을 읽을 때 최근접 정수 좌표를 사용하고 이미지 경계로 제한하라. OpenCV의 BGR을 Rerun 로그의 RGB로 변환하라. 같은 색상으로 검은 배경에 반지름 12픽셀의 원을 그려 PNG를 만들고, 카메라의 3D 이미지 평면에 기록하라.
5. 누적 지도에서는 카메라마다 두 LiDAR를 통틀어 같은 픽셀의 최소 깊이에 해당하는 점을 색상 후보로 삼아라. 점에 후보가 여럿이면 `((u - cx) / width)^2 + ((v - cy) / height)^2`가 가장 작은 후보의 색을 사용하라. 후보가 없는 점은 RGB `(128, 128, 128)`을 사용하라. 센서와 프레임마다 고유한 엔티티에 월드 좌표 점군을 한 번씩 기록해 앞선 스캔이 누적 지도에 남도록 하라.

## Rerun Blueprint와 엔티티 경로

`.rbl`은 Viewer의 뷰, 엔티티 필터, 표시 범위와 배치를 저장하는 Blueprint다. 기존 `code/kapture_views.rbl`을 우선 재사용하라. `RecordingStream`의 애플리케이션 ID는 Blueprint와 동일한 `gangnam_b2_session1_8_sensors_10_poses`로 유지하라. `spawn()` 또는 `save()`에 성공한 뒤, 센서 데이터를 기록하기 전에 CMake가 제공하는 경로로 Blueprint를 로드하라.

```cpp
rec.try_log_file_from_path(KAPTURE_BLUEPRINT).throw_on_failure();
```

| 엔티티 경로 | 기록 내용 |
| --- | --- |
| `/world/cameras/<camera_id>/{trajectory,origins,axes}` | 카메라 궤적, 원점, 좌표축 |
| `/world/camera_views/<camera_id>` 및 `/world/camera_views/<camera_id>/image` | `Pinhole`, 카메라 변환, 투영 PNG |
| `/world/lidars/<lidar_id>/{trajectory,origins,axes,point_cloud}` | LiDAR 궤적, 원점, 현재 축과 점군 |
| `/world/lidars/lidar0/frame_label` | 현재 프레임 번호와 데이터셋 인덱스 |
| `/camera_originals/<camera_id>` | 원본 RGB 이미지 |
| `/camera_projections/<camera_id>/<lidar_id>` | LiDAR별 2D 투영점 |
| `/world/accumulated_map/<lidar_id>/scan_<index:04d>` | 프레임별 색상 점군 |

- 카메라별 탭은 왼쪽 `3D World`, 오른쪽 위 `LiDAR Projection`, 오른쪽 아래 `Original RGB`로 구성된다. 3D 뷰는 `/world` 아래에서 누적 지도와 다른 카메라의 이미지 평면을 제외한다. 투영 뷰는 검은 배경을 사용하며 기본 Blueprint 범위는 X `[0, 2592]`, Y `[0, 2048]`이다.
- `Accumulated Map` 탭은 `/world/accumulated_map/**`와 두 LiDAR의 `/trajectory`를 표시한다. 자동 뷰 생성과 자동 배치는 끈다.
- RBL이 없거나 센서 ID·해상도를 바꿔야 하면, Python 참조 코드에서 첫 선택 프레임의 카메라·LiDAR ID와 카메라 내부 파라미터를 읽어 `camera_blueprint(camera_ids, camera_intrinsics, lidar_ids)`를 호출하라. 반환된 Blueprint를 `blueprint.save(application_id=APPLICATION_ID, path="code/kapture_views.rbl")`로 저장하라. Viewer에서 같은 배치를 구성해 `.rbl`로 내보내도 된다. 생성한 파일은 `pixi run rerun rrd verify code/kapture_views.rbl`로 검사하라.

## 완료 확인

`1_Introduce_Rerun/`에서 실행하라. 빌드와 실데이터 기록은 임시 디렉터리에 저장하라.

```bash
check_dir=$(mktemp -d)
pixi run cmake -S . -B "$check_dir/build" -DCMAKE_BUILD_TYPE=Release
pixi run cmake --build "$check_dir/build" --target visualize_kapture_poses --parallel
pixi run "$check_dir/build/visualize_kapture_poses" --help
pixi run rerun rrd verify code/kapture_views.rbl
pixi run "$check_dir/build/visualize_kapture_poses" ../dataset "$check_dir/gangnam.rrd"
pixi run rerun rrd verify "$check_dir/gangnam.rrd"
pixi run rerun "$check_dir/gangnam.rrd"
```

- 기본 데이터에서 선택 인덱스가 `0..45`, 총 포즈 수가 `368`, 최대 시간 차이가 `100 ms` 이하인지 확인하라.
- Viewer에서 카메라 6개 탭과 누적 지도 탭을 확인하라. `frame_index`를 움직였을 때 원본 이미지, 투영, 현재 LiDAR 점군과 라벨이 함께 바뀌고, 누적 지도에는 현재 프레임까지의 스캔이 남아야 한다. 저장한 기록을 열었을 때도 레이아웃이 적용되는지 확인하라.
- 데이터셋 없이도 확인할 수 있도록 비자명한 좌표 변환이나 투영 계산에 작은 테스트 또는 `assert` 검증을 남겨라. 실데이터나 GUI에 접근할 수 없는 경우에는 실행한 검사와 확인하지 못한 항목을 보고하라.

# Rerun의 시각화 데이터 저장 방식

## 1. RBL 파일과 RRD 파일

Rerun에서는 시각화 환경과 시각화 데이터를 각각 `.rbl` 파일과 `.rrd` 파일로 저장할 수 있다.

| 구분 | RBL (.rbl) | RRD (.rrd) |
|---|---|---|
| 명칭 | Rerun Blueprint | Rerun Recording |
| 저장 대상 | 시각화 환경 및 화면 구성 | 기록된 시각화 데이터 |
| RGB Image | 저장하지 않음 | 기록했다면 저장 |
| Point Cloud | 저장하지 않음 | 기록했다면 저장 |
| Camera Pose 및 Trajectory | 저장하지 않음 | 기록했다면 저장 |
| 화면 배치 및 View 설정 | 저장 | 함께 포함될 수 있음 |
| 원본 데이터셋 없이 시각화 | 불가능 | 가능 |

## 2. RBL (Rerun Blueprint)

RBL은 Rerun Viewer의 시각화 환경 및 화면 구성을 저장하는 파일이다.

### 저장되는 정보

- 2D 및 3D View의 배치와 크기
- 각 View의 종류 및 데이터 경로
- 3D 카메라의 시점 설정
- Entity의 표시 및 숨김 설정
- 패널 구성 및 시각화 설정

Rerun은 Application ID를 기준으로 Blueprint를 관리한다.
따라서 동일한 Application ID를 사용하면 프로그램을 다시 실행했을 때 이전에 설정한 시각화 환경을 재사용할 수 있다.

RBL 파일에는 RGB Image, Point Cloud, Trajectory 등의 실제 시각화 데이터는 저장되지 않는다.

## 3. RRD (Rerun Recording)

RRD는 Rerun SDK를 통해 기록된 실제 시각화 데이터를 저장하는 파일이다.

Rerun은 시각화 화면을 스크린샷이나 동영상 형태로 저장하는 것이 아니라, 시각화에 사용되는 데이터 자체를 저장한다.

### 데이터 처리 및 저장 과정

1. C++ 프로그램에서 원본 데이터셋을 불러온다.
2. 알고리즘을 실행하여 필요한 데이터를 처리한다.
3. `rec.log()`를 이용해 시각화할 데이터를 Rerun에 전달한다.
4. Rerun Viewer에서 전달받은 데이터를 시각화한다.
5. Recording을 저장하면 기록된 데이터가 `.rrd` 파일로 저장된다.

## 4. RRD 파일의 데이터 저장 범위

RRD 파일은 원본 데이터셋 전체를 자동으로 복사하는 것이 아니라, Rerun SDK의 `rec.log()`를 통해 기록한 데이터를 저장한다.

예를 들어, 원본 데이터셋에 1,000장의 RGB Image가 존재하고, 이 중 10장의 RGB Image만 Rerun에 기록했다면 RRD 파일에는 해당 10장의 RGB Image만 저장된다.

### Visual Odometry 프로젝트의 저장 범위 예시

| 데이터 | 저장 여부 |
|---|---|
| Rerun에 기록한 RGB Image | O |
| Rerun에 기록하지 않은 RGB Image | X |
| Rerun에 기록한 Point Cloud | O |
| Rerun에 기록한 Keypoint 좌표 | O |
| Rerun에 기록한 Feature Matching 결과 | O |
| Rerun에 기록한 Ground Truth Trajectory | O |
| Rerun에 기록한 Estimated Trajectory | O |
| C++ 내부에서만 사용한 Descriptor | X |
| C++ 내부에서만 사용한 Essential Matrix | X |
| C++ 내부에서만 사용한 회전 행렬 및 평행 이동 벡터 | X |
| C++ Source Code | X |
| 원본 데이터셋의 폴더 구조 | X |

즉, C++ 프로그램에서 사용하거나 계산한 모든 데이터가 저장되는 것이 아니라, Rerun에 명시적으로 기록한 데이터만 저장된다.

또한 RGB Image를 리사이징하거나 압축한 뒤 Rerun에 기록했다면, 원본 이미지가 아닌 처리된 이미지 데이터가 저장된다.

## 5. RRD 파일 저장 방법

### 5-1. Rerun Viewer에서 직접 저장

1. C++ 프로그램을 실행한다.
2. Rerun Viewer에서 시각화 결과를 확인한다.
3. File 메뉴에서 Recording 저장 기능을 선택한다.
4. `.rrd` 파일로 저장한다.

### 5-2. C++ 코드에서 자동 저장

`rerun::RecordingStream`의 `save()` 함수를 이용하여 데이터를 RRD 파일에 직접 기록할 수 있다.

```cpp
const auto rec =
    rerun::RecordingStream("visual_odometry");

rec.save("visual_odometry.rrd").exit_on_failure();

// 이후 rec.log()를 통해 데이터 기록
```

`save()`를 설정한 이후 `rec.log()`를 통해 전달되는 데이터가 지정된 RRD 파일에 기록된다.

## 6. 저장된 RRD 파일 실행 방법

터미널에서 다음 명령어를 입력하면 저장된 RRD 파일을 Rerun Viewer에서 열 수 있다.

```bash
rerun visual_odometry.rrd
```

RRD 파일에는 시각화에 사용되는 실제 데이터가 포함되어 있으므로 원본 데이터셋이나 기존 C++ 프로그램 없이도 저장된 시각화 결과를 다시 확인할 수 있다.

### 가능한 작업

- Timeline을 이동하며 프레임별 데이터 확인
- RGB Image 확인
- Point Cloud 확인
- Feature Matching 결과 확인
- Ground Truth 및 Estimated Trajectory 비교
- 3D 화면 회전, 확대 및 축소
- 시각화 환경 재구성

단, 기존 알고리즘을 다시 실행하는 것이 아니라 이전에 기록한 데이터를 불러와 시각화하는 방식이다.

## 7. 시각화 재생과 알고리즘 재실행의 차이

| 구분 | RRD 파일 재생 | 알고리즘 재실행 |
|---|---|---|
| Rerun Viewer | 필요 | 시각화 시 필요 |
| RRD 파일 | 필요 | 불필요 |
| 원본 데이터셋 | 불필요 | 필요 |
| C++ 실행 파일 | 불필요 | 필요 |
| C++ Source Code | 불필요 | 재빌드 시 필요 |
| OpenCV 및 Eigen | 불필요 | 프로그램 의존성에 따라 필요 |
| 특징점 검출 및 매칭 | 수행하지 않음 | 수행 |
| Essential Matrix 추정 | 수행하지 않음 | 수행 |
| Pose 및 Trajectory 추정 | 수행하지 않음 | 수행 |

## 8. Visual Odometry 실험 결과 관리 예시

각 알고리즘의 시각화 결과를 개별 RRD 파일로 저장하고, 시각화 환경을 RBL 파일로 저장하면 실험 결과를 효율적으로 관리할 수 있다.

```text
experiment_results/
├── SIFT_BF.rrd
├── ORB_BF.rrd
├── ALIKED_BF.rrd
├── DISK_BF.rrd
├── ALIKED_LightGlue.rrd
├── DISK_LightGlue.rrd
├── visual_odometry.rbl
├── performance_summary.csv
└── performance_pairs.csv
```

### 장점

- 알고리즘을 다시 실행하지 않고 기존 실험 결과를 확인할 수 있다.
- 알고리즘 및 파라미터 변경 전후의 결과를 보존할 수 있다.
- 원본 데이터셋이 없는 다른 컴퓨터에서도 시각화 결과를 확인할 수 있다.
- 연구실 세미나 및 발표에서 기존 실험 결과를 재생할 수 있다.
- 동일한 Blueprint를 이용하여 여러 알고리즘의 결과를 비교할 수 있다.

## 9. 핵심 정리

- **RBL:** Rerun Viewer의 시각화 환경 및 화면 구성을 저장하는 파일이다.
- **RRD:** Rerun SDK를 통해 기록된 실제 시각화 데이터를 저장하는 파일이다.
- RRD는 원본 데이터셋 전체가 아닌 Rerun에 기록된 데이터만 저장한다.
- RRD 파일이 있다면 원본 데이터셋과 C++ 프로그램 없이도 기존 시각화 결과를 다시 확인할 수 있다.
- RRD 파일을 실행하는 것은 알고리즘을 재실행하는 것이 아니라, 기존에 기록된 데이터를 다시 시각화하는 것이다.

## 참고 문헌 및 링크

- [Rerun 공식 문서](https://rerun.io/docs)
- [Rerun - RRD Format](https://rerun.io/docs/concepts/logging-and-ingestion/rrd-format)
- [Rerun - Recordings](https://rerun.io/docs/concepts/logging-and-ingestion/recordings)
- [Rerun - Blueprints](https://rerun.io/docs/concepts/visualization/blueprints)