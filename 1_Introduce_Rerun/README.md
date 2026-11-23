# Rerun 센서 데이터 시각화

강남역 B2 데이터셋의 Kapture 형식 카메라 및 LiDAR 포즈, 이미지와 점군을 [Rerun](https://rerun.io/)으로 시각화하는 프로젝트입니다.

## 주요 기능

- 카메라와 LiDAR의 위치, 좌표축 및 이동 궤적을 3D 공간에 표시
- 타임스탬프가 가까운 카메라와 LiDAR 데이터를 연결하고 점군을 카메라 이미지에 투영
- 카메라별 원본 RGB 이미지와 LiDAR 투영 결과를 탭으로 확인
- 프레임 타임라인을 이용한 탐색

## 준비

- Linux x86-64 환경 (`pixi.toml`에 지정된 플랫폼)과 GUI 환경
- [Pixi](https://pixi.sh/), CMake 3.20 이상, C++17 이상을 지원하는 컴파일러
- 별도로 준비한 강남역 B2 카메라 및 LiDAR 데이터셋

데이터셋은 용량 때문에 이 저장소에 포함되지 않습니다. 각 데이터셋의 사용 조건과 라이선스를 확인한 뒤 `rerun_project/dataset/`에 아래 구조로 배치하세요. `dataset/`과 `1_Introduce_Rerun/`은 같은 상위 디렉터리에 둡니다. `records_data/`에는 각 레코드 목록이 가리키는 이미지와 점군 파일이 필요합니다.

```text
dataset/
├── Mapping_GangnamStation_B2/B2/release/mapping/sensors/
│   ├── trajectories.txt
│   ├── records_camera.txt
│   ├── sensors.txt
│   └── records_data/
└── LiDAR_GangnamStation_B2/B2/release/mapping_lidar_only/sensors/
    ├── trajectories.txt
    ├── records_lidar.txt
    └── records_data/
```

## 실행

`1_Introduce_Rerun/`에서 실행합니다. Pixi가 Rerun C++ SDK, Viewer, Eigen, OpenCV를 설치합니다.

```bash
pixi install
pixi run cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
pixi run cmake --build build --parallel
pixi run ./build/visualize_kapture_poses
```

실행하면 Rerun Viewer가 열립니다. 첫 번째 세션의 시작부터 46개 프레임을 사용하며, 카메라와 LiDAR의 타임스탬프 차이를 최대 0.1초까지 허용합니다. 시작 인덱스와 프레임 수는 C++ 소스 상단에서 변경할 수 있습니다.

다른 데이터셋 경로를 지정하려면 첫 번째 인수로 전달합니다. 두 번째 인수에 `.rrd` 경로를 지정하면 Viewer를 열지 않고 기록을 저장합니다.

```bash
pixi run ./build/visualize_kapture_poses ../dataset ./gangnam.rrd
pixi run rerun ./gangnam.rrd
```

기본 뷰 배치는 강남역 B2 센서 ID와 해상도에 맞춘 `code/kapture_views.rbl`에 저장되어 있습니다. 프로그램은 Rerun C++ SDK의 `log_file_from_path` 계열 API로 이 파일을 불러옵니다. [Rerun C++ 시작 가이드](https://rerun.io/docs/getting-started) · [Blueprint 로딩 문서](https://rerun.io/docs/howto/visualization/build-a-blueprint-programmatically)

## 파일 구성

- `code/visualize_kapture_poses.cpp` — 데이터 로딩과 시각화
- `code/kapture_views.rbl` — 카메라별 탭 및 누적 지도 뷰 배치
- `CMakeLists.txt` — C++ 빌드 설정
- [rerun_docs_py_kr.md](rerun_docs_py_kr.md) — Rerun Python API 한국어 사용 가이드
- [rerun_docs_cpp_kr.md](rerun_docs_cpp_kr.md) — Rerun C++ API 한국어 사용 가이드
- `pixi.toml`, `pixi.lock`: 실행 환경과 의존성 잠금 파일
- `../dataset/` — 상위 디렉터리에 별도로 준비하는 로컬 데이터셋

Pixi 환경, Python 캐시와 Rerun 기록 파일(`.rrd`)은 `.gitignore`에서 제외합니다.
