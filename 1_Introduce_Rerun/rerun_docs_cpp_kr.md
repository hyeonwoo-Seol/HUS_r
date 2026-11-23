# Rerun C++ API 사용 가이드

이 문서는 C++ 코드에서 Rerun API를 직접 호출할 때 참고하는 가이드입니다. 함수·클래스의 역할과 인자를 먼저 설명하고, 뒤에서 3D 점군, 센서 궤적, 타임라인, 카메라 이미지와 뷰 배치를 독립 실행 예제로 다룹니다. 이 저장소의 **Rerun C++ SDK 0.41 계열**과 **C++17**을 기준으로 합니다. [Rerun 시작 가이드](https://rerun.io/docs/getting-started) · [C++ 프로젝트 설정](https://rerun.io/docs/getting-started/project-setup/cpp)

## 기본 사용 방식

```cpp
#include <rerun.hpp>

int main() {
    const rerun::RecordingStream rec("my_project");
    rec.spawn().throw_on_failure();
    rec.log("world/points", rerun::Points3D({{0, 0, 0}}));
}
```

`rerun::RecordingStream`은 기록 세션을 관리합니다. `rerun::Points3D`, `rerun::Pinhole` 같은 **아키타입(archetype)**은 기록할 데이터의 종류와 필드를 묶습니다. 필수 데이터는 생성자나 정적 팩터리 함수에 전달하고 선택 필드는 `.with_colors(...)` 같은 메서드로 이어 붙입니다. 만든 아키타입을 `rec.log(경로, 아키타입)`에 전달하면 기록됩니다. 아래 API 예제의 `rec`은 위와 같이 준비한 기록 스트림입니다.

## API 빠른 찾기

| API | 무엇을 하는가 |
| --- | --- |
| [`RecordingStream`, `spawn`, `save`](#기록-초기화와-viewer-실행) | 세션을 만들고 Viewer를 열거나 파일로 저장 |
| [`log`, `log_static`](#엔티티-경로에-데이터-기록) | 경로에 시간별 또는 정적 데이터 기록 |
| [`set_time_sequence`, `set_time_duration_secs`, `set_time_timestamp_secs_since_epoch`](#기록할-프레임과-시간-지정) | 이후 기록에 연결할 타임라인 값 지정 |
| [`Points3D`](#3d-점과-라벨), [`Points2D`](#2d-점), [`Radius::ui_points`](#화면-기준-반지름) | 3D·2D 점, 라벨, 화면 기준 반지름 |
| [`LineStrips3D`](#연속된-3d-선), [`Arrows3D`](#3d-화살표) | 궤적과 방향 벡터 |
| [`Pinhole`](#카메라-내부-파라미터), [`Transform3D`](#3d-좌표-변환), [`EncodedImage`](#인코딩된-이미지) | 카메라 모델, 자세, 인코딩 이미지 |
| [`try_log_file_from_path`](#화면과-뷰-구성) | 공간 뷰, 표시 범위, 가로·세로 배치와 탭을 저장한 Blueprint 로드 |

## 기록과 시간 API

### 기록 초기화와 Viewer 실행

`rerun::RecordingStream(application_id)`에서 `application_id`는 애플리케이션을 구분하는 문자열입니다. `rec.spawn()`은 Viewer를 별도 프로세스로 실행하고 기록을 연결합니다. 파일로 남기려면 기록 전에 `rec.save("recording.rrd").throw_on_failure()`를 호출합니다. 저장한 파일은 `rerun recording.rrd`로 열 수 있습니다. `throw_on_failure()`는 실패한 경우 예외를 발생시킵니다. [공식 C++ API](https://ref.rerun.io/docs/cpp/)

### 엔티티 경로에 데이터 기록

| 메서드 | 인자와 동작 |
| --- | --- |
| `rec.log(entity_path, archetype)` | 계층 경로에 현재 타임라인 값을 붙여 기록 |
| `rec.log_static(entity_path, archetype)` | 모든 타임라인의 모든 시점에 적용되는 정적 데이터 기록 |

```cpp
rec.log_static("world/sensor/origins", rerun::Points3D({{0, 0, 0}}));
rec.set_time_sequence("frame_index", 10);
rec.log("world/lidar/points", rerun::Points3D({{1, 2, 3}, {2, 3, 4}}));
```

엔티티 경로는 Rerun 내부의 계층 주소입니다. 같은 경로의 동일한 컴포넌트에 정적 데이터와 시간별 데이터를 섞으면 정적 데이터가 시간별 값을 가릴 수 있습니다. [엔티티 경로](https://rerun.io/docs/concepts/logging-and-ingestion/entity-path) · [정적 데이터](https://rerun.io/docs/concepts/logging-and-ingestion/static)

### 기록할 프레임과 시간 지정

| 메서드 | 두 번째 인자 |
| --- | --- |
| `rec.set_time_sequence(timeline, sequence)` | 정수형 프레임 번호 또는 순번 |
| `rec.set_time_duration_secs(timeline, seconds)` | 경과 시간(초) |
| `rec.set_time_timestamp_secs_since_epoch(timeline, seconds)` | Unix epoch 기준 절대 시각(초) |

첫 번째 인자는 타임라인 이름입니다. 같은 이름에는 계속 같은 종류의 값을 사용합니다. 설정은 현재 스레드에서 해당 스트림에 이후 기록하는 데이터에 적용됩니다. 기본 조회는 선택한 시점 이하의 가장 최근 값을 보여줍니다. 특정 프레임을 건너뛰면 이전 데이터가 계속 보일 수 있습니다. [타임라인](https://rerun.io/docs/concepts/logging-and-ingestion/timelines)

## 3D·2D 데이터 아키타입

### 3D 점과 라벨

`rerun::Points3D(positions)`는 `[x, y, z]` 위치 목록을 받습니다. 위치를 동적으로 모을 때는 `std::vector<rerun::Position3D>`를 사용할 수 있습니다.

| 선택 메서드 | 값 |
| --- | --- |
| `with_radii` | 점 반지름 목록. 일반 숫자는 공간 단위 |
| `with_colors` | RGB 또는 RGBA 색상 목록. 채널 값은 0–255 |
| `with_labels`, `with_show_labels` | 라벨 문자열 목록과 표시 여부 |

색상과 반지름을 하나씩 주면 모든 점에 적용할 수 있습니다. 점별 값을 지정할 때는 위치와 순서를 맞춥니다.

```cpp
rec.log("world/poses", rerun::Points3D({{0, 0, 0}, {1, 0, 0}})
    .with_colors({rerun::Color(255, 105, 180)}).with_radii({0.025f}));
rec.log("world/label", rerun::Points3D({{0, 0, 0.25f}})
    .with_radii({0.0f}).with_labels({"Frame 1"}).with_show_labels(true));
```

[Points3D](https://rerun.io/docs/reference/types/archetypes/points3d)

### 2D 점

`rerun::Points2D(positions)`는 `[u, v]` 같은 2D 좌표 목록을 받습니다. 이미지 투영과 색상 샘플링은 애플리케이션에서 먼저 계산합니다. `Points3D`와 같은 반지름, 색상, 라벨 옵션을 사용할 수 있고, `with_draw_order(value)` 값이 클수록 위에 그려집니다.

```cpp
rec.log("projection/lidar", rerun::Points2D({{100.2f, 50.5f}, {200, 80}})
    .with_colors({rerun::Color(255, 0, 0), rerun::Color(0, 255, 0)})
    .with_radii({rerun::Radius::ui_points(2.0f)}));
```

[Points2D](https://rerun.io/docs/reference/types/archetypes/points2d)

### 화면 기준 반지름

`rerun::Radius::ui_points(2.0f)`는 화면 UI 포인트 단위로 반지름 하나를 만듭니다. `with_radii({ ... })`에 공통 값 하나 또는 인스턴스별 값을 전달합니다. 일반 숫자는 공간 좌표 단위이므로 확대·축소와 함께 크기가 변합니다. UI 포인트는 Viewer의 UI 스케일을 따르며, 원본 이미지에 점을 그리는 픽셀 반지름은 이미지 생성 코드에서 따로 정합니다. [Points2D 반지름 예제](https://rerun.io/docs/reference/types/archetypes/points2d)

### 연속된 3D 선

`rerun::LineStrips3D(strips)`는 `rerun::components::LineStrip3D` 목록을 받습니다. 각 선에 들어 있는 순서 있는 3D 좌표를 연결합니다. `with_colors`, `with_radii`, `with_labels`, `with_show_labels`로 색상, 반지름과 라벨을 지정할 수 있습니다.

```cpp
const rerun::components::LineStrip3D trajectory({{0, 0, 0}, {1, 0, 0}, {1, 1, 0}});
rec.log("world/trajectory", rerun::LineStrips3D({trajectory})
    .with_colors({rerun::Color(255, 255, 255)}).with_radii({0.0035f}));
```

[LineStrips3D](https://rerun.io/docs/reference/types/archetypes/line_strips3d)

### 3D 화살표

`rerun::Arrows3D::from_vectors(vectors)`는 각 화살표의 방향과 길이를 담은 벡터 목록을 받습니다. `with_origins(origins)`로 시작점을 지정하며, 생략하면 원점에서 시작합니다. 반지름, 색상 및 라벨을 함께 지정할 수 있습니다. 센서의 XYZ 축은 센서→월드 회전행렬의 각 열에 화살표 길이를 곱해 구합니다.

```cpp
rec.log("world/axes", rerun::Arrows3D::from_vectors({{0.2f, 0, 0}, {0, 0.2f, 0}, {0, 0, 0.2f}})
    .with_origins({{1, 2, 3}, {1, 2, 3}, {1, 2, 3}})
    .with_colors({rerun::Color(255, 0, 0), rerun::Color(0, 255, 0), rerun::Color(0, 0, 255)})
    .with_labels({"X", "Y", "Z"}).with_show_labels(true));
```

[Arrows3D](https://rerun.io/docs/reference/types/archetypes/arrows3d)

## 카메라와 이미지 아키타입

### 카메라 내부 파라미터

`rerun::Pinhole::from_focal_length_and_resolution({fx, fy}, {width, height})`는 주점을 이미지 중심으로 설정합니다. 보정된 주점 `[cx, cy]`를 사용하려면 `PinholeProjection::from_mat3x3`에 투영 행렬을 **열 우선 순서**로 전달합니다. 초점거리, 해상도, 주점의 단위는 픽셀입니다.

```cpp
const float projection[] = {500, 0, 0, 0, 500, 0, 320, 240, 1};
rec.log_static("world/camera",
    rerun::Pinhole(rerun::components::PinholeProjection::from_mat3x3(projection))
        .with_resolution({640, 480})
        .with_camera_xyz(rerun::components::ViewCoordinates::RDF)
        .with_image_plane_distance(0.5f));
```

`RDF`는 오른쪽·아래·앞을 뜻합니다. `with_image_plane_distance`는 3D에서 카메라 원점과 이미지 평면 사이의 표시 거리만 조절합니다. 카메라의 위치와 자세는 `Transform3D`에 기록합니다. 고정 내부 파라미터는 정적으로 기록할 수 있고, 이미지 평면에 올릴 이미지는 카메라 엔티티의 자식 경로에 기록합니다. 렌즈 왜곡 보정과 RGB 샘플링은 별도로 수행합니다. [Pinhole](https://rerun.io/docs/reference/types/archetypes/pinhole) · [이미지 평면 거리](https://rerun.io/docs/reference/types/components/image_plane_distance)

### 3D 좌표 변환

`rerun::Transform3D::from_translation_mat3x3(translation, columns)`는 이동 벡터와 3×3 행렬의 세 열을 받습니다. 이동만 설정할 때는 `from_translation`, 쿼터니언이나 축·각 회전과 함께 설정할 때는 `from_translation_rotation`을 사용할 수 있습니다.

```cpp
const rerun::encodings::Vec3D columns[] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
rec.log("world/camera", rerun::Transform3D::from_translation_mat3x3({1, 2, 0.5f}, columns));
```

이 예제는 자식인 카메라 좌표를 부모인 월드 좌표로 변환합니다. 데이터셋이 월드→카메라 변환을 제공한다면 역변환해 전달하거나 `.with_relation(rerun::components::TransformRelation::ChildFromParent)`로 입력 방향을 지정합니다. 데이터셋의 행렬 저장 순서와 SDK에 전달할 열 순서를 함께 확인합니다. [Transform3D](https://rerun.io/docs/reference/types/archetypes/transform3d)

### 인코딩된 이미지

| API | 인자와 동작 |
| --- | --- |
| `EncodedImage::from_file(path)` | JPG·PNG 등의 파일을 읽고 `Result<EncodedImage>` 반환 |
| `EncodedImage::from_bytes(bytes, media_type)` | 인코딩된 바이트와 선택 MIME 형식으로 아키타입 생성 |
| `with_opacity(value)`, `with_draw_order(value)` | 불투명도와 2D 레이어 순서 설정 |

```cpp
rec.log("images/original", rerun::EncodedImage::from_file("image.jpg").value_or_throw());
// png_bytes에는 PNG로 인코딩된 바이트가 들어 있어야 합니다.
rec.log("world/camera/image", rerun::EncodedImage::from_bytes(png_bytes, "image/png"));
```

원시 RGB 픽셀은 `rerun::Image`로 기록하거나 OpenCV의 `cv::imencode` 등으로 인코딩한 뒤 `EncodedImage`에 전달합니다. [EncodedImage](https://rerun.io/docs/reference/types/archetypes/encoded_image)

## 화면과 뷰 구성

C++ SDK 0.41에서는 Viewer나 Python SDK에서 저장한 **Blueprint 파일(`.rbl`)**을 불러와 레이아웃을 적용합니다. `Spatial2DView`, `Spatial3DView`, `VisualBounds2D`, `Horizontal`, `Vertical`, `Tabs`에 해당하는 설정을 Blueprint 파일에 담습니다. [Blueprint 만들기와 파일 로드](https://rerun.io/docs/howto/visualization/build-a-blueprint-programmatically)

### 2D·3D 공간 뷰와 엔티티 필터

| 뷰 설정 | 용도 |
| --- | --- |
| 뷰 종류와 이름 | 2D 또는 3D 공간 뷰를 선택하고 Viewer에 표시할 이름 지정 |
| Origin | 뷰의 기준 엔티티 경로. 예를 들어 `/world` |
| Contents | 엔티티 경로의 포함·제외 규칙. `$origin/**`는 기준 경로와 그 하위 경로 |
| Background | 배경 색상. 예를 들어 2D 투영 뷰의 검정 RGB `[0, 0, 0]` |

예를 들어 카메라별 3D 뷰에서 현재 탭의 카메라만 포함하려면 아래 필터를 사용합니다. 더 구체적인 경로의 규칙이 우선하고 구체성이 같으면 뒤의 규칙이 우선합니다.

```text
+ /world/**
- /world/camera_views/**
+ /world/camera_views/camera0/**
```

[공간 뷰](https://rerun.io/docs/reference/types/views) · [엔티티 경로와 필터](https://rerun.io/docs/concepts/logging-and-ingestion/entity-path)

### 2D 뷰 좌표 범위

2D 뷰의 Visual Bounds에 X 범위 `[0, 640]`, Y 범위 `[0, 480]`을 지정하면 해당 좌표가 화면에 들어옵니다. 뷰와 이미지의 종횡비가 다르면 여백이 생길 수 있습니다. 이미지 좌표를 표시할 때는 원본 이미지의 너비와 높이를 사용합니다. [Spatial2DView](https://rerun.io/docs/reference/types/views/spatial2d_view)

### 가로·세로·탭 배치 및 적용

뷰를 가로 컨테이너에 넣으면 좌우로, 세로 컨테이너에 넣으면 상하로 배치됩니다. 탭 컨테이너에 카메라별 레이아웃을 넣으면 선택한 카메라의 레이아웃을 볼 수 있습니다. 수동 구성을 고정할 때는 Blueprint의 자동 뷰 생성과 자동 배치를 끕니다.

기록 스트림을 Viewer나 파일에 연결한 뒤 다음과 같이 `.rbl`을 전달합니다. 상대 경로는 실행 디렉터리를 기준으로 해석됩니다. Blueprint의 뷰 경로는 프로그램이 기록하는 엔티티 경로와 맞아야 합니다.

```cpp
rec.try_log_file_from_path("code/kapture_views.rbl").throw_on_failure();
```

## 독립 실행 예제

## 1. 준비와 기본 개념

### 설치 및 실행

이 저장소에서 `pixi install`을 실행하면 C++ SDK, Viewer와 OpenCV가 설치됩니다. 별도 예제 디렉터리에 아래 `CMakeLists.txt`와 실행할 C++ 코드 한 블록을 `main.cpp`로 저장합니다. OpenCV는 4–6절에서 이미지를 생성하고 RGB를 샘플링할 때 사용합니다.

```cmake
cmake_minimum_required(VERSION 3.20)
project(rerun_example LANGUAGES CXX)
find_package(rerun_sdk CONFIG REQUIRED)
find_package(OpenCV CONFIG REQUIRED COMPONENTS core imgproc imgcodecs)
add_executable(rerun_example main.cpp)
target_compile_features(rerun_example PRIVATE cxx_std_17)
target_link_libraries(rerun_example PRIVATE rerun_sdk ${OpenCV_LIBS})
```

저장소 루트에서 `/path/to/example`을 예제 파일을 저장한 경로로 바꿔 실행합니다. 다른 예제를 실행할 때는 `main.cpp`를 교체한 뒤 빌드 명령을 다시 실행합니다.

```bash
pixi install
pixi run cmake -S /path/to/example -B /path/to/example/build -DCMAKE_PREFIX_PATH="$PWD/.pixi/envs/default"
pixi run cmake --build /path/to/example/build --parallel
pixi run /path/to/example/build/rerun_example
```

첫 예제로 이 문서의 **기본 사용 방식**에 있는 코드를 사용하면 Viewer의 `world/points`에 3D 점이 표시됩니다. 설치된 Viewer 버전은 `pixi run rerun --version`으로 확인할 수 있습니다. 새 프로젝트에서 SDK를 직접 받으려면 공식 CMake 가이드의 `FetchContent` 방식을 사용할 수 있습니다. [C++ 프로젝트 설정](https://rerun.io/docs/getting-started/project-setup/cpp)

### 엔티티 경로

```text
world/
├── cameras/camera0/origins
├── lidars/lidar0/point_cloud
└── camera_views/camera0/image
camera_projections/camera0/lidar0
camera_originals/camera0
```

부모 카메라 엔티티의 `Transform3D`와 `Pinhole`은 자식 이미지를 3D 공간에 배치하는 데 쓰입니다. 독립적인 2D 뷰의 투영점과 원본 이미지는 별도 경로에 기록하면 각 뷰에서 따로 선택할 수 있습니다.

## 2. 3D 점, 궤적, 좌표축 표시

```cpp
#include <rerun.hpp>
#include <array>
#include <vector>

int main() {
    const rerun::RecordingStream rec("trajectory_example");
    rec.spawn().throw_on_failure();

    const std::vector<rerun::encodings::Vec3D> positions{{0, 0, 0}, {0.5f, 0, 0}, {1, 0.5f, 0}};
    std::vector<rerun::Position3D> origins(positions.begin(), positions.end());
    rec.log_static("world/sensor/origins", rerun::Points3D(origins)
        .with_colors({rerun::Color(255, 105, 180)}).with_radii({0.025f}));
    rec.log_static("world/sensor/trajectory", rerun::LineStrips3D({rerun::components::LineStrip3D(positions)})
        .with_colors({rerun::Color(255, 255, 255)}).with_radii({0.0035f}));

    // 센서→월드 회전행렬의 세 열에 축 길이 0.2를 곱한 값입니다.
    const std::array<rerun::Vector3D, 3> axes{{{0.2f, 0, 0}, {0, 0.2f, 0}, {0, 0, 0.2f}}};
    const std::array<rerun::Color, 3> axis_colors{{{255, 0, 0}, {0, 255, 0}, {0, 0, 255}}};
    std::vector<rerun::Position3D> starts;
    std::vector<rerun::Vector3D> vectors;
    std::vector<rerun::Color> colors;
    for (const auto& position : origins) {
        starts.insert(starts.end(), axes.size(), position);
        vectors.insert(vectors.end(), axes.begin(), axes.end());
        colors.insert(colors.end(), axis_colors.begin(), axis_colors.end());
    }
    rec.log_static("world/sensor/axes", rerun::Arrows3D::from_vectors(vectors)
        .with_origins(starts).with_colors(colors).with_radii({0.012f}));
}
```

모든 포즈에 단위 회전을 적용한 예입니다. 실제 포즈마다 회전이 다르면 각 센서→월드 행렬의 열에서 방향 벡터를 구합니다. 한 선에는 한 궤적의 위치를 순서대로 넣고, 화살표 배열은 시작점·방향·색상의 순서를 맞춥니다.

## 3. 타임라인과 정적·동적 데이터

```cpp
#include <rerun.hpp>
#include <string>
#include <vector>

int main() {
    const rerun::RecordingStream rec("timeline_example");
    rec.spawn().throw_on_failure();

    const std::vector<rerun::encodings::Vec3D> positions{{0, 0, 0}, {0.5f, 0, 0}, {1, 0, 0}};
    const std::vector<rerun::Position3D> origins(positions.begin(), positions.end());
    rec.log_static("world/lidar/trajectory", rerun::LineStrips3D({rerun::components::LineStrip3D(positions)})
        .with_colors({rerun::Color(255, 255, 255)}));
    rec.log_static("world/lidar/origins", rerun::Points3D(origins)
        .with_colors({rerun::Color(255, 255, 255)}).with_radii({0.025f}));

    for (int frame = 0; frame < 3; ++frame) {
        rec.set_time_sequence("frame_index", frame);
        const float x = frame * 0.5f;
        rec.log("world/lidar/point_cloud", rerun::Points3D({{x, 0.5f, 0}, {x + 0.2f, 0.5f, 0.1f}}));
        rec.log("world/lidar/axes", rerun::Arrows3D::from_vectors({{0.15f, 0, 0}, {0, 0.15f, 0}, {0, 0, 0.15f}})
            .with_origins({{x, 0, 0}, {x, 0, 0}, {x, 0, 0}})
            .with_colors({rerun::Color(0, 200, 255)}).with_radii({0.006f})
            .with_labels({"X", "Y", "Z"}).with_show_labels(true));
        rec.log("world/lidar/frame_label", rerun::Points3D({{x, 0, 0.25f}})
            .with_radii({0.0f}).with_labels({"Frame " + std::to_string(frame + 1) + " / 3"})
            .with_show_labels(true));
    }
}
```

Viewer에서 `frame_index`를 선택하면 궤적과 원점은 고정되고 점군, 축, 라벨이 바뀝니다. 반지름이 0인 점에 프레임 라벨을 붙였습니다. 점군을 지워야 하는 시점에는 빈 점군이나 `rerun::Clear(false)`을 해당 경로에 기록합니다.

## 4. 카메라 포즈와 이미지 평면

```cpp
#include <rerun.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

int main() {
    const rerun::RecordingStream rec("camera_plane_example");
    rec.spawn().throw_on_failure();
    rec.set_time_sequence("frame_index", 0);

    rec.log_static("world/camera", rerun::Pinhole::from_focal_length_and_resolution({500, 500}, {640, 480})
        .with_camera_xyz(rerun::components::ViewCoordinates::RDF)
        .with_image_plane_distance(0.5f));
    const rerun::encodings::Vec3D columns[] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    rec.log("world/camera", rerun::Transform3D::from_translation_mat3x3({1, 2, 0.5f}, columns));

    cv::Mat plane(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::circle(plane, {320, 240}, 12, cv::Scalar(30, 100, 255), cv::FILLED);
    std::vector<uint8_t> png;
    if (!cv::imencode(".png", plane, png)) {
        throw std::runtime_error("PNG encoding failed");
    }
    rec.log("world/camera/image", rerun::EncodedImage::from_bytes(std::move(png), "image/png"));
}
```

OpenCV 색상 순서는 BGR입니다. 원을 그리는 반지름 12는 이미지 픽셀 단위입니다. 카메라가 움직이는 경우 프레임마다 `set_time_sequence`를 호출하고 같은 카메라 경로에 새 변환과 자식 이미지를 기록합니다.

## 5. RGB 색상을 가진 2D 투영점

```cpp
#include <rerun.hpp>
#include <opencv2/core.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

int main() {
    const rerun::RecordingStream rec("projection_example");
    rec.spawn().throw_on_failure();

    constexpr int width = 640;
    constexpr int height = 480;
    cv::Mat original(height, width, CV_8UC3);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            original.at<cv::Vec3b>(y, x) = cv::Vec3b(80, y * 255 / (height - 1), x * 255 / (width - 1));
        }
    }

    const std::vector<cv::Point2f> projected{{100.2f, 50.5f}, {200, 80}, {639.8f, 479.8f}, {-1, 10}};
    std::vector<rerun::Position2D> points;
    std::vector<rerun::Color> colors;
    for (const auto& point : projected) {
        const float u = point.x;
        const float v = point.y;
        if (!std::isfinite(u) || !std::isfinite(v) || u < 0 || u >= width || v < 0 || v >= height) {
            continue;
        }
        const int x = std::clamp(static_cast<int>(std::lround(u)), 0, width - 1);
        const int y = std::clamp(static_cast<int>(std::lround(v)), 0, height - 1);
        const auto bgr = original.at<cv::Vec3b>(y, x);
        points.emplace_back(u, v);
        colors.emplace_back(bgr[2], bgr[1], bgr[0]);
    }
    rec.log("projection/lidar0", rerun::Points2D(points)
        .with_colors(colors).with_radii({rerun::Radius::ui_points(2.0f)}));
}
```

이 예제는 이미 투영된 픽셀 좌표를 입력으로 사용합니다. 화면에 기록하는 점은 소수 좌표를 유지합니다. 색상을 읽을 때만 최근접 픽셀로 반올림하고 이미지 경계로 제한합니다. LiDAR가 여러 대라면 같은 카메라 이미지에서 각각 색상을 읽고 `projection/lidar0`, `projection/lidar1`처럼 경로를 나눕니다. 실제 JPG는 `cv::imread(path, cv::IMREAD_COLOR)`로 읽고 `empty()`로 읽기 실패를 확인합니다. 투영 뷰를 고정하려면 Viewer에서 Origin이 `/projection`인 2D 뷰를 만들고, 검정 배경과 X 범위 `[0, 640]`, Y 범위 `[0, 480]`을 설정합니다. 저장한 Blueprint는 앞 절의 `try_log_file_from_path`로 로드할 수 있습니다.

## 6. 3D·투영·원본 뷰와 카메라 탭 구성

다음 예제는 카메라 두 대의 3D 이미지 평면, 2D 투영점, 원본 이미지를 외부 데이터셋 없이 생성합니다. 첫 번째 실행 인자로 선택적으로 Blueprint 파일 경로를 전달할 수 있습니다. 인자를 생략한 첫 실행에서는 Viewer의 Blueprint 패널에서 아래 레이아웃을 구성하고 `.rbl`로 저장합니다.

| 계층 | 설정 |
| --- | --- |
| 최상위 Tabs | `camera0`, `camera1` 가로 컨테이너를 각각 탭으로 배치 |
| 각 탭의 왼쪽 | 3D World. Origin은 `/world`. 위 공간 뷰 절의 필터에서 마지막 경로를 현재 카메라로 맞춤 |
| 각 탭의 오른쪽 위 | LiDAR Projection. Origin은 `/camera_projections/<카메라 ID>`. 검정 배경, X `[0, 640]`, Y `[0, 480]` |
| 각 탭의 오른쪽 아래 | Original RGB. Origin은 `/camera_originals/<카메라 ID>` |

```cpp
#include <rerun.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

rerun::EncodedImage encode_png(const cv::Mat& image) {
    std::vector<uint8_t> png;
    if (!cv::imencode(".png", image, png)) {
        throw std::runtime_error("PNG encoding failed");
    }
    return rerun::EncodedImage::from_bytes(std::move(png), "image/png");
}

int main(int argc, char** argv) {
    const rerun::RecordingStream rec("camera_tabs_example");
    rec.spawn().throw_on_failure();
    if (argc > 1) {
        rec.try_log_file_from_path(argv[1]).throw_on_failure();
    }
    constexpr int width = 640;
    constexpr int height = 480;
    rec.set_time_sequence("frame_index", 0);
    rec.log("world/points", rerun::Points3D({{0, 0, 2}, {0.3f, 0.2f, 2}}).with_radii({0.03f}));

    const std::vector<rerun::Position2D> points{{200, 150}, {400, 300}};
    const std::vector<rerun::Color> colors{{255, 100, 30}, {30, 200, 255}};
    for (int index = 0; index < 2; ++index) {
        const auto camera_id = "camera" + std::to_string(index);
        const auto camera_path = "world/camera_views/" + camera_id;
        rec.log_static(camera_path, rerun::Pinhole::from_focal_length_and_resolution({500, 500}, {width, height})
            .with_camera_xyz(rerun::components::ViewCoordinates::RDF)
            .with_image_plane_distance(0.5f));
        rec.log(camera_path, rerun::Transform3D::from_translation({static_cast<float>(index), 0, 0}));

        const cv::Mat original(height, width, CV_8UC3, cv::Scalar(120, 80, 40));
        rec.log("camera_originals/" + camera_id, encode_png(original));

        cv::Mat plane(height, width, CV_8UC3, cv::Scalar(0, 0, 0));
        cv::circle(plane, {200, 150}, 12, cv::Scalar(30, 100, 255), cv::FILLED);
        cv::circle(plane, {400, 300}, 12, cv::Scalar(255, 200, 30), cv::FILLED);

        rec.log("camera_projections/" + camera_id + "/lidar0",
            rerun::Points2D(points).with_colors(colors).with_radii({rerun::Radius::ui_points(2.0f)}));
        rec.log(camera_path + "/image", encode_png(plane));
    }
}
```

Viewer 메뉴의 **Save blueprint…**로 저장한 파일을 다음 실행에 전달합니다.

```bash
pixi run /path/to/example/build/rerun_example /path/to/camera_tabs.rbl
```

이 예제의 색상은 배치 확인용입니다. 실제 데이터에는 5절의 픽셀 샘플링을 사용합니다. 카메라를 여섯 대로 늘릴 때는 각 ID에 맞는 파라미터, 변환, 이미지와 투영점을 기록하고 Blueprint에 같은 ID의 탭을 추가합니다. 카메라별 해상도가 다르면 2D 범위도 각각 설정합니다. 이 저장소의 [시각화 코드](code/visualize_kapture_poses.cpp)와 [기본 Blueprint](code/kapture_views.rbl)는 실제 강남역 B2 센서 구성의 예입니다. [Blueprint 개념](https://rerun.io/docs/concepts/visualization/blueprints) · [Blueprint 로드](https://rerun.io/docs/howto/visualization/build-a-blueprint-programmatically)

## 7. 작업별로 찾기

| 원하는 작업 | 사용할 C++ API 또는 설정 | 참고 절 |
| --- | --- | --- |
| Viewer 실행과 기록 | `RecordingStream`, `spawn`, `log` | 1 |
| 3D 점군과 포즈 원점 | `Points3D` | 2, 3 |
| 이동 궤적 | `LineStrips3D` | 2 |
| XYZ 화살표와 라벨 | `Arrows3D::from_vectors`, `with_labels` | 2, 3 |
| 프레임 전환과 정적 데이터 | `set_time_sequence`, `log_static` | 3 |
| 프레임 텍스트 라벨 | `Points3D::with_labels`, `with_show_labels` | 3 |
| 카메라 모델과 포즈 | `Pinhole`, `Transform3D` | 4 |
| JPG·PNG 및 3D 이미지 평면 | `EncodedImage::from_file`, `EncodedImage::from_bytes` | 4, 6 |
| 점별 RGB 색상의 2D 투영 | `Points2D`, `Radius::ui_points` | 5 |
| 뷰, 배경, 범위, 탭 | Blueprint 파일과 `try_log_file_from_path` | 6 |
