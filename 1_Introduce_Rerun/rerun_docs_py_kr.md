# Rerun Python API 사용 가이드

이 문서는 Python 코드에서 Rerun API를 직접 호출할 때 참고하는 가이드입니다. 먼저 사용한 **함수·클래스의 역할과 인자**를 설명하고, 뒤에 각 기능을 조합한 독립 실행 예제를 제공합니다. 설명은 설치된 **Rerun SDK 0.41.0**과 공식 문서를 기준으로 합니다.

## 기본 사용 방식

```python
import rerun as rr
import rerun.blueprint as rrb

rr.init("my_project", spawn=True)
rr.log("world/points", rr.Points3D([[0, 0, 0]]))
```

`rr`은 데이터를 기록하는 Rerun 모듈이고, `rrb`는 Viewer의 뷰와 레이아웃을 만드는 Blueprint 모듈입니다. `Points3D`, `Pinhole`처럼 기록할 데이터의 종류와 필드를 묶은 클래스는 **아키타입(archetype)**입니다. 아키타입을 생성하는 것만으로는 기록되지 않으며 보통 `rr.log(경로, 아키타입)`에 전달합니다. 반면 `rrb.Spatial2DView` 등은 기록된 데이터를 보여줄 뷰의 설정입니다.

아래 호출 형식은 **이 코드에서 쓰거나 재사용할 가능성이 높은 인자만 추린 것**입니다. `*` 뒤의 인자는 `이름=값` 형태로 전달해야 합니다. 선택 인자의 기본값이 `None`이면 명시적으로 값을 지정하지 않는다는 뜻이며, 실제 표시에는 Viewer의 기본 설정이 적용될 수 있습니다. 전체 인자는 각 공식 문서를 참고하세요.

## API 빠른 찾기

| API | 무엇을 하는가 |
| --- | --- |
| [`rr.init`](#rrinit--기록-초기화와-viewer-실행) | 기록 세션을 초기화하고 필요하면 Viewer를 실행 |
| [`rr.log`](#rrlog--엔티티-경로에-데이터-기록) | 경로에 점, 이미지, 카메라 모델 등의 데이터를 기록 |
| [`rr.set_time`](#rrset_time--기록할-프레임-지정) | 이후 기록에 연결할 프레임 또는 시각 지정 |
| [`rr.Points3D`](#rrpoints3d--3d-점과-라벨) / [`rr.Points2D`](#rrpoints2d--2d-점) | 3D 또는 2D 점을 표현할 데이터 생성 |
| [`rr.Radius.ui_points`](#rrradiusui_points--화면-기준-반지름) | 점·선 등의 반지름을 화면 UI 포인트 단위로 지정 |
| [`rr.LineStrips3D`](#rrlinestrips3d--연속된-3d-선) | 연속된 점을 연결한 궤적 데이터 생성 |
| [`rr.Arrows3D`](#rrarrows3d--3d-화살표) | 시작점과 방향 벡터로 화살표 데이터 생성 |
| [`rr.Pinhole`](#rrpinhole--카메라-내부-파라미터) | 카메라의 투영 모델과 이미지 평면 설정 |
| [`rr.Transform3D`](#rrtransform3d--3d-좌표-변환) | 엔티티의 평행이동·회전 등 공간 변환 설정 |
| [`rr.EncodedImage`](#rrencodedimage--인코딩된-이미지) | JPG·PNG 등의 인코딩된 이미지 데이터 생성 |
| [`rrb.Spatial2DView` / `rrb.Spatial3DView`](#rrbspatial2dview--rrbspatial3dview--공간-뷰) | 2D·3D 데이터를 보여줄 뷰 설정 |
| [`rrb.VisualBounds2D`](#rrbvisualbounds2d--2d-뷰-좌표-범위) | 2D 뷰에서 보장해 표시할 좌표 범위 설정 |
| [`rrb.Horizontal` / `rrb.Vertical` / `rrb.Tabs`](#rrbhorizontal--rrbvertical--rrbtabs--화면-배치) | 뷰를 가로·세로·탭으로 배치 |
| [`rrb.Blueprint` / `rr.send_blueprint`](#rrbblueprint--rrsend_blueprint--뷰-구성-적용) | 레이아웃을 묶고 Viewer에 적용 |

## 기록과 시간 API

### `rr.init` — 기록 초기화와 Viewer 실행

```text
rr.init(application_id, *, spawn=False)
```

Rerun 기록을 초기화합니다. 보통 다른 Rerun 기록 작업 전에 한 번 호출합니다.

| 인자 | 필수 | 설명 |
| --- | --- | --- |
| `application_id` | 예 | 애플리케이션을 구분할 문자열. 예: `"sensor_viewer"` |
| `spawn` | 아니요, 기본 `False` | `True`이면 Viewer를 별도 프로세스로 실행합니다. |

```python
rr.init("sensor_viewer", spawn=True)
```

`spawn=False`는 Viewer를 자동 실행하지 않습니다. 데이터를 외부 Viewer 등에 보내려면 별도 연결 또는 저장 설정이 필요합니다. [공식 Python API](https://ref.rerun.io/docs/python/main/).

### `rr.log` — 엔티티 경로에 데이터 기록

```text
rr.log(entity_path, entity, *, static=False)
```

Rerun에 데이터 이벤트를 기록하는 핵심 함수입니다. 예를 들어 `rr.Points3D(...)`가 **어떤 데이터인지**를 만들고, `rr.log(...)`가 그 데이터를 **어느 경로에 기록할지** 지정합니다.

| 인자 | 필수 | 설명 |
| --- | --- | --- |
| `entity_path` | 예 | 데이터를 식별하는 계층 경로 문자열. 예: `"world/lidar/points"` |
| `entity` | 예 | 기록할 아키타입 등 Rerun 컴포넌트 데이터. 예: `rr.Points3D(...)` |
| `static` | 아니요, 기본 `False` | `True`이면 시간에 묶이지 않는 정적 데이터로 기록합니다. |

```python
# 항상 표시할 포즈 원점
rr.log("world/sensor/origins", rr.Points3D([[0, 0, 0]]), static=True)

# 현재 설정된 타임라인 시점에 표시할 점군
rr.set_time("frame_index", sequence=10)
rr.log("world/lidar/points", rr.Points3D([[1, 2, 3], [2, 3, 4]]))
```

경로는 파일 경로가 아니라 Rerun 내부의 데이터 주소입니다. 한 경로에 프레임마다 데이터를 기록하면 Viewer가 선택한 시점의 데이터를 조회합니다. 같은 경로의 같은 컴포넌트에 정적 데이터와 시간별 데이터를 함께 기록하면 정적 데이터가 시간별 데이터를 가릴 수 있습니다. [엔티티 경로](https://rerun.io/docs/concepts/logging-and-ingestion/entity-path), [정적 데이터](https://rerun.io/docs/concepts/logging-and-ingestion/static).

### `rr.set_time` — 기록할 프레임 지정

```text
rr.set_time(timeline, *, sequence=None, duration=None, timestamp=None)
```

현재 스레드에서 이후 기록할 데이터에 연결할 타임라인 값을 지정합니다.

| 인자 | 필수 | 설명 |
| --- | --- | --- |
| `timeline` | 예 | 타임라인 이름 문자열. 예: `"frame_index"` |
| `sequence` | 셋 중 하나 | 정수형 프레임 번호나 순번 |
| `duration` | 셋 중 하나 | 경과 시간. 숫자는 초 단위로 해석 |
| `timestamp` | 셋 중 하나 | 절대 시각. 숫자는 Unix epoch 기준 초 단위로 해석 |

한 호출에 `sequence`, `duration`, `timestamp` 중 **하나만** 지정하고, 같은 이름의 타임라인에는 계속 같은 종류를 사용합니다.

```python
for frame in range(3):
    rr.set_time("frame_index", sequence=frame)
    rr.log("world/point", rr.Points3D([[frame, 0, 0]]))
```

기본 조회는 선택 시점 이하의 가장 최근 값을 보여줍니다. 어느 프레임의 기록을 생략하면 이전 데이터가 계속 보일 수 있습니다. `static=True`인 데이터는 타임라인을 이동해도 표시됩니다. [공식 타임라인 문서](https://rerun.io/docs/concepts/logging-and-ingestion/timelines).

## 3D·2D 데이터 아키타입

### `rr.Points3D` — 3D 점과 라벨

```text
rr.Points3D(positions, *, radii=None, colors=None, labels=None, show_labels=None)
```

3차원 점군, 포즈 원점 또는 위치에 붙은 텍스트를 표현할 데이터를 만듭니다.

| 인자 | 필수 | 설명 |
| --- | --- | --- |
| `positions` | 예 | 점 위치 `[N, 3]`: 각 행이 `[x, y, z]` |
| `radii` | 아니요 | 공통 반지름 또는 점별 반지름. 숫자는 공간 단위 |
| `colors` | 아니요 | 공통 RGB/RGBA 또는 점별 색상. 정수 색상 채널은 0–255 |
| `labels` | 아니요 | 점에 표시할 문자열 또는 문자열 목록 |
| `show_labels` | 아니요 | 라벨 표시 여부. `True`로 명시하면 표시하도록 요청 |

```python
rr.log("world/poses", rr.Points3D(
    [[0, 0, 0], [1, 0, 0]], colors=[255, 105, 180], radii=0.025,
))
rr.log("world/label", rr.Points3D(
    [[0, 0, 0.25]], radii=0.0, labels=["Frame 1"], show_labels=True,
))
```

점마다 다른 값을 지정할 때는 점과 색상·라벨의 순서를 맞춥니다. [공식 Points3D 문서](https://rerun.io/docs/reference/types/archetypes/points3d).

### `rr.Points2D` — 2D 점

```text
rr.Points2D(positions, *, radii=None, colors=None, labels=None, show_labels=None, draw_order=None)
```

이미 계산된 이미지 좌표나 2D 좌표를 점으로 표시할 데이터를 만듭니다. `Points2D` 자체는 3D LiDAR 점을 카메라 픽셀에 투영하거나 이미지 색상을 샘플링하지 않습니다.

| 인자 | 필수 | 설명 |
| --- | --- | --- |
| `positions` | 예 | 점 위치 `[N, 2]`: 예를 들어 각 행이 이미지의 `[u, v]` |
| `radii` | 아니요 | 공통 또는 점별 반지름. 기본 숫자는 공간 단위 |
| `colors` | 아니요 | 공통 RGB/RGBA 또는 `[N, 3]` / `[N, 4]` 점별 색상 |
| `labels`, `show_labels` | 아니요 | 점 라벨 및 표시 여부 |
| `draw_order` | 아니요 | 2D 레이어 순서. 더 큰 값이 위에 그려짐 |

```python
rr.log("projection/lidar", rr.Points2D(
    [[100.2, 50.5], [200.0, 80.0]],
    colors=[[255, 0, 0], [0, 255, 0]],
    radii=rr.Radius.ui_points(2.0),
))
```

2D 투영점과 원본 이미지를 분리된 뷰에 표시하려면 두 데이터를 서로 다른 엔티티 경로에 기록합니다. [공식 Points2D 문서](https://rerun.io/docs/reference/types/archetypes/points2d).

### `rr.Radius.ui_points` — 화면 기준 반지름

```python
rr.Radius.ui_points(radii)
```

점이나 선의 `radii` 값에 사용할 화면 UI 포인트 단위 반지름을 만듭니다. 숫자 하나 또는 반지름 배열을 전달할 수 있습니다.

```python
rr.Points2D([[100, 50]], radii=rr.Radius.ui_points(2.0))
```

공간 좌표의 확대·축소에 영향을 받는 일반 숫자 반지름과 달리 화면 기준 크기를 지정합니다. UI 스케일의 영향을 받으며, 이미지 자체에 그린 픽셀의 크기는 바꾸지 않습니다. [공식 반지름 예제](https://rerun.io/docs/reference/types/archetypes/points2d).

### `rr.LineStrips3D` — 연속된 3D 선

```text
rr.LineStrips3D(strips, *, radii=None, colors=None, labels=None, show_labels=None)
```

여러 3D 점을 순서대로 연결한 선을 표현합니다. 센서 이동 경로나 궤적에 사용합니다.

| 인자 | 필수 | 설명 |
| --- | --- | --- |
| `strips` | 예 | 선 목록. 각 선은 `[N, 3]` 형태의 순서 있는 점 목록 |
| `radii` | 아니요 | 선의 반지름. 일반 숫자는 공간 단위 |
| `colors` | 아니요 | 공통 또는 선별 RGB/RGBA 색상 |
| `labels`, `show_labels` | 아니요 | 선의 라벨과 표시 여부 |

```python
trajectory = [[0, 0, 0], [1, 0, 0], [1, 1, 0]]
rr.log("world/trajectory", rr.LineStrips3D([trajectory], colors=[255, 255, 255], radii=0.0035))
```

대괄호 `[trajectory]`는 궤적 하나를 담은 목록입니다. [공식 LineStrips3D 문서](https://rerun.io/docs/reference/types/archetypes/line_strips3d).

### `rr.Arrows3D` — 3D 화살표

```text
rr.Arrows3D(*, vectors, origins=None, radii=None, colors=None, labels=None, show_labels=None)
```

좌표축, 속도, 방향 등의 벡터를 화살표로 표현합니다. 모든 인자를 이름으로 전달합니다.

| 인자 | 필수 | 설명 |
| --- | --- | --- |
| `vectors` | 예 | 각 화살표의 방향과 길이 `[N, 3]`. 끝점 좌표가 아님 |
| `origins` | 아니요 | 각 화살표가 시작할 위치 `[N, 3]`. 생략 시 원점 사용 |
| `radii` | 아니요 | 화살표 반지름 |
| `colors` | 아니요 | 공통 또는 화살표별 RGB/RGBA 색상 |
| `labels`, `show_labels` | 아니요 | 축 이름 등의 라벨과 표시 여부 |

```python
rr.log("world/axes", rr.Arrows3D(
    origins=[[1, 2, 3]] * 3,
    vectors=[[0.2, 0, 0], [0, 0.2, 0], [0, 0, 0.2]],
    colors=[[255, 0, 0], [0, 255, 0], [0, 0, 255]],
    labels=["X", "Y", "Z"], show_labels=True,
))
```

회전된 센서 축은 센서→월드 회전행렬의 세 열을 방향 벡터로 사용하고 각각 원하는 길이를 곱합니다. [공식 Arrows3D 문서](https://rerun.io/docs/reference/types/archetypes/arrows3d).

## 카메라와 이미지 아키타입

### `rr.Pinhole` — 카메라 내부 파라미터

```text
rr.Pinhole(*, resolution=None, focal_length=None, principal_point=None,
           camera_xyz=None, image_plane_distance=None)
```

핀홀 카메라의 투영 관계와 3D 뷰에 표시할 카메라 이미지 평면을 정의합니다. Rerun은 `focal_length`, `principal_point` 등으로 투영 행렬을 구성할 수 있습니다. 인자는 사용 사례에 필요한 것만 제시했습니다.

| 인자 | 필수 | 설명 |
| --- | --- | --- |
| `resolution` | 권장 | 이미지 크기 `[width, height]`, 픽셀 단위 |
| `focal_length` | 사용 방식에 따라 필요 | 초점거리 하나 또는 `[fx, fy]`, 픽셀 단위 |
| `principal_point` | 아니요 | 이미지 주점 `[cx, cy]`, 픽셀 단위 |
| `camera_xyz` | 아니요 | 카메라 좌표축 방향. `rr.ViewCoordinates.RDF`는 오른쪽·아래·앞 |
| `image_plane_distance` | 아니요 | 3D 뷰에서 카메라 원점과 이미지 평면 사이의 표시 거리 |

```python
rr.log("world/camera", rr.Pinhole(
    resolution=[640, 480],
    focal_length=[500, 500],
    principal_point=[320, 240],
    camera_xyz=rr.ViewCoordinates.RDF,
    image_plane_distance=0.5,
), static=True)
```

위와 같이 내부 파라미터가 프레임마다 같으면 정적으로 기록할 수 있습니다. 해당 카메라 경로의 자식에 이미지를 기록하면 이미지 평면으로 표시할 수 있습니다. `image_plane_distance`는 **3D 표시용**이며 투영 수학 자체를 바꾸지 않습니다. 카메라의 월드 위치·자세는 `Transform3D`로 별도 지정합니다.

카메라 왜곡 계수 처리를 별도로 구현했다면 그 결과를 사용해야 합니다. `Pinhole` 호출이 임의의 렌즈 왜곡 보정이나 RGB 샘플링을 대신하지 않습니다. [공식 Pinhole 문서](https://rerun.io/docs/reference/types/archetypes/pinhole), [이미지 평면 거리](https://rerun.io/docs/reference/types/components/image_plane_distance).

### `rr.Transform3D` — 3D 좌표 변환

```text
rr.Transform3D(*, translation=None, rotation=None, mat3x3=None, from_parent=None)
```

엔티티의 좌표계를 다른 좌표계에 배치하기 위한 평행이동·회전 등의 변환 데이터를 만듭니다. 카메라의 월드 위치와 방향을 기록할 때 사용할 수 있습니다.

| 인자 | 필수 | 설명 |
| --- | --- | --- |
| `translation` | 아니요 | 이동 벡터 `[x, y, z]` |
| `rotation` | 아니요 | 쿼터니언 또는 축·각 형태의 회전 |
| `mat3x3` | 아니요 | 3×3 선형 변환 행렬. 순수 회전행렬도 전달 가능 |
| `from_parent` | 아니요 | 변환 방향 설정. 방향을 바꿔 쓰려면 입력 데이터 정의를 확인 |

```python
import numpy as np

# 카메라 로컬 좌표를 월드 좌표로 변환하는 포즈 예시
rr.log("world/camera", rr.Transform3D(
    translation=[1.0, 2.0, 0.5],
    mat3x3=np.eye(3),
))
```

데이터가 반대 방향인 월드→센서 포즈라면 필요한 방향으로 역변환해야 합니다. 위치·행렬의 행/열 해석을 데이터셋의 정의와 함께 확인하세요. [공식 Transform3D 문서](https://rerun.io/docs/reference/types/archetypes/transform3d).

### `rr.EncodedImage` — 인코딩된 이미지

```text
rr.EncodedImage(*, path=None, contents=None, media_type=None, opacity=None, draw_order=None)
```

JPG·PNG처럼 이미 인코딩된 이미지 파일이나 바이트를 Rerun에 기록할 데이터로 만듭니다.

| 인자 | 필수 | 설명 |
| --- | --- | --- |
| `path` | 입력 방식 중 하나 | 이미지 파일 경로 문자열 또는 `Path` |
| `contents` | 입력 방식 중 하나 | 인코딩된 이미지 바이트 또는 바이너리 스트림 |
| `media_type` | 선택 | MIME 형식. 메모리의 PNG 바이트는 `"image/png"`처럼 명시 가능 |
| `opacity` | 아니요 | 이미지 불투명도 |
| `draw_order` | 아니요 | 2D 레이어 순서 |

```python
rr.log("images/original", rr.EncodedImage(path="image.jpg"))
# png_bytes에는 PNG로 이미 인코딩된 bytes가 들어 있어야 합니다.
rr.log("world/camera/image", rr.EncodedImage(contents=png_bytes, media_type="image/png"))
```

`path` 또는 `contents` 중 사용할 입력 방식을 지정합니다. 단순한 NumPy RGB 배열은 인코딩된 PNG 바이트가 아니므로 Pillow 등으로 먼저 인코딩하거나, 별도의 이미지 아키타입을 사용해야 합니다. [공식 EncodedImage 문서](https://rerun.io/docs/reference/types/archetypes/encoded_image).

## Blueprint API: 화면과 뷰 구성

### `rrb.Spatial2DView` / `rrb.Spatial3DView` — 공간 뷰

```text
rrb.Spatial2DView(*, origin="/", contents="$origin/**", name=None,
                  background=None, visual_bounds=None)
rrb.Spatial3DView(*, origin="/", contents="$origin/**", name=None,
                  background=None)
```

각각 2D 또는 3D 공간 데이터를 보여주는 **뷰 설정**을 만듭니다. 데이터 기록은 `rr.log`로 별도 수행합니다.

| 인자 | 필수 | 설명 |
| --- | --- | --- |
| `origin` | 아니요, 기본 `"/"` | 뷰의 기준 엔티티 경로 |
| `contents` | 아니요, 기본 `"$origin/**"` | 표시할 엔티티 경로의 포함·제외 규칙 |
| `name` | 아니요 | Viewer에 표시할 뷰 이름 |
| `background` | 아니요 | 뷰 배경 설정. 예: 검정 RGB `[0, 0, 0]` |
| `visual_bounds` | 아니요, 2D 뷰 | `rrb.VisualBounds2D`로 보장해 표시할 좌표 범위 |

```python
projection_view = rrb.Spatial2DView(
    origin="/camera_projections/camera0",
    name="LiDAR Projection",
    background=[0, 0, 0],
    visual_bounds=rrb.VisualBounds2D(x_range=[0, 640], y_range=[0, 480]),
)
world_view = rrb.Spatial3DView(
    origin="/world", name="3D World",
    contents=["+ /world/**", "- /world/camera_views/**", "+ /world/camera_views/camera0/**"],
)
```

`/**`는 해당 경로와 모든 하위 경로를 뜻합니다. 필터는 일치하는 규칙 중 더 구체적인 경로가 우선하며, 같은 구체성이면 뒤의 규칙이 우선합니다. 위 예제는 모든 카메라 뷰를 제외하고 `camera0` 하위만 다시 포함합니다. [Spatial2DView](https://rerun.io/docs/reference/types/views/spatial2d_view), [엔티티 필터](https://rerun.io/docs/concepts/logging-and-ingestion/entity-path).

### `rrb.VisualBounds2D` — 2D 뷰 좌표 범위

```text
rrb.VisualBounds2D(*, x_range=None, y_range=None)
```

2D 뷰에서 보장해 보여줄 좌표 범위를 지정합니다. 각 범위는 `[최솟값, 최댓값]`입니다.

```python
bounds = rrb.VisualBounds2D(x_range=[0, 640], y_range=[0, 480])
rrb.Spatial2DView(origin="/projection", visual_bounds=bounds)
```

뷰의 가로세로 비율에 따라 지정 범위 바깥의 여백도 보일 수 있습니다. 픽셀 좌표의 점을 보여준다면 원본 이미지의 너비와 높이를 사용합니다. [공식 Spatial2DView 문서](https://rerun.io/docs/reference/types/views/spatial2d_view).

### `rrb.Horizontal` / `rrb.Vertical` / `rrb.Tabs` — 화면 배치

```python
rrb.Horizontal(*views_or_containers, column_shares=None, name=None)
rrb.Vertical(*views_or_containers, row_shares=None, name=None)
rrb.Tabs(*views_or_containers, active_tab=None, name=None)
```

`Horizontal`은 항목을 좌우로, `Vertical`은 위아래로 배치하고, `Tabs`는 탭으로 전환합니다. 각 항목은 뷰 또는 다른 컨테이너입니다. `column_shares`, `row_shares`는 각 열·행의 상대 비율을 지정합니다. `name`은 컨테이너 이름이고 `active_tab`은 활성 탭 인덱스 또는 ID입니다.

```python
layout = rrb.Horizontal(
    rrb.Spatial3DView(origin="/world"),
    rrb.Vertical(
        rrb.Spatial2DView(origin="/projection"),
        rrb.Spatial2DView(origin="/original"),
    ),
    name="camera0",
)
tabs = rrb.Tabs(layout)
```

이 객체를 만든 뒤 `Blueprint`에 넣어 Viewer에 전달해야 합니다. [공식 Blueprint API](https://ref.rerun.io/docs/python/stable/common/blueprint_views/).

### `rrb.Blueprint` / `rr.send_blueprint` — 뷰 구성 적용

```text
rrb.Blueprint(*parts, auto_layout=None, auto_views=None, collapse_panels=False)
rr.send_blueprint(blueprint, *, make_active=True, make_default=True)
```

`Blueprint`는 뷰와 컨테이너를 하나의 레이아웃으로 묶고, `send_blueprint`는 그 설정을 Viewer에 전달합니다.

| 인자 | 소속 | 설명 |
| --- | --- | --- |
| `*parts` | `Blueprint` | 뷰나 컨테이너 등 Blueprint 구성 요소 |
| `auto_layout` | `Blueprint` | 자동 배치 허용 여부. 직접 구성할 때 `False` 사용 |
| `auto_views` | `Blueprint` | 자동 뷰 생성 허용 여부. 직접 구성할 때 `False` 사용 |
| `collapse_panels` | `Blueprint` | 사이드 패널을 접을지 여부. 기본 `False` |
| `blueprint` | `send_blueprint` | 전달할 Blueprint 객체 |
| `make_active`, `make_default` | `send_blueprint` | 각각 현재 활성 설정 및 기본 설정으로 적용할지 여부. 기본 `True` |

```python
view = rrb.Spatial3DView(origin="/world", name="World")
blueprint = rrb.Blueprint(view, auto_views=False, auto_layout=False)
rr.send_blueprint(blueprint)
```

## 독립 실행 예제

아래부터는 위 API들을 실제로 조합하는 예제입니다. 각 Python 코드 블록은 독립 실행을 기준으로 합니다.

## 1. 준비와 기본 개념

### 설치 및 실행

새 프로젝트에서는 Python 환경에 Rerun SDK와 예제에서 사용할 라이브러리를 설치합니다.

```bash
python -m pip install "rerun-sdk==0.41.0" numpy pillow
```

아래 내용을 예를 들어 `basic.py`로 저장하고 `python basic.py`로 실행합니다.

```python
import rerun as rr

# 기록 세션을 초기화하고 Viewer를 실행합니다.
rr.init("basic_example", spawn=True)

# world/points 경로에 3D 점을 기록합니다.
rr.log("world/points", rr.Points3D([[0, 0, 0], [1, 1, 1]]))
```

- `rr.init(이름, spawn=True)`: 애플리케이션을 초기화하고 Viewer를 실행합니다.
- `rr.log(경로, 데이터)`: 지정한 **엔티티 경로**에 시각화할 데이터를 기록합니다.
- `rr.Points3D`처럼 데이터의 종류를 나타내는 객체를 Rerun에서는 **아키타입(archetype)**이라고 합니다.

실행 환경에 이미 `rerun-sdk`가 설치돼 있다면 버전은 `python -c "import rerun; print(rerun.__version__)"`으로 확인할 수 있습니다.

### 엔티티 경로

경로는 `/`로 구분되는 계층 구조입니다. 서로 다른 센서나 데이터 종류를 별도 경로로 기록하면 Viewer에서 선택하거나 뷰별로 표시할 수 있습니다.

```text
world/
├── cameras/camera0/origins
├── lidars/lidar0/point_cloud
└── camera_views/camera0/image
camera_projections/camera0/lidar0
camera_originals/camera0
```

부모 경로의 `Transform3D`나 `Pinhole` 같은 공간 정보는 자식 엔티티와 함께 사용됩니다. 따라서 카메라 이미지 평면에 올릴 이미지는 카메라 `Pinhole` 경로의 자식으로 기록합니다. 별도 2D 뷰만을 위한 데이터는 독립 경로에 둘 수 있습니다.

참고: [엔티티 경로 공식 문서](https://rerun.io/docs/concepts/logging-and-ingestion/entity-path).

## 2. 3D 점, 궤적, 좌표축 표시

다음 예제는 세 개의 센서 위치를 점으로, 이동 경로를 흰 선으로, 각 위치의 로컬 좌표축을 RGB 화살표로 표시합니다.

```python
import numpy as np
import rerun as rr

rr.init("poses_example", spawn=True)

# 각 행이 하나의 월드 좌표 [x, y, z]입니다.
positions = np.array([
    [0.0, 0.0, 0.0],
    [0.5, 0.2, 0.0],
    [1.0, 0.4, 0.2],
])

# 각 센서의 로컬 좌표계를 월드 좌표계로 바꾸는 회전행렬입니다.
# 여기서는 이해를 위해 세 포즈의 방향을 모두 단위행렬로 설정합니다.
rotations = np.repeat(np.eye(3)[None, :, :], len(positions), axis=0)
axis_colors = np.array([[255, 0, 0], [0, 255, 0], [0, 0, 255]])
axis_length = 0.25

# 모든 포즈 원점을 한 번에 표시합니다.
rr.log(
    "world/sensor/origins",
    rr.Points3D(positions, colors=[255, 105, 180], radii=0.025),
    static=True,
)

# 한 궤적의 연속된 점을 선으로 연결합니다.
rr.log(
    "world/sensor/trajectory",
    rr.LineStrips3D([positions], colors=[255, 255, 255], radii=0.0035),
    static=True,
)

origins, vectors, colors = [], [], []
for position, rotation in zip(positions, rotations):
    for axis in range(3):
        origins.append(position)
        vectors.append(rotation[:, axis] * axis_length)
        colors.append(axis_colors[axis])

rr.log(
    "world/sensor/axes",
    rr.Arrows3D(
        origins=np.asarray(origins),
        vectors=np.asarray(vectors),
        colors=np.asarray(colors),
        radii=0.012,
    ),
    static=True,
)
```

- `Points3D(positions, colors=..., radii=...)`: `[N, 3]` 좌표를 점으로 표시합니다. 색상은 전체 점에 하나 또는 점마다 지정할 수 있습니다.
- `LineStrips3D([positions])`: 하나의 점 목록을 연속된 선으로 연결합니다. 여러 궤적은 점 목록을 여러 개 전달합니다.
- `Arrows3D(origins=..., vectors=...)`: 화살표의 시작점과 **끝점이 아닌 방향 벡터**를 전달합니다. 벡터의 길이가 화살표 길이입니다.
- 위 예제에서 숫자로 지정한 `radii`는 화면 픽셀이 아니라 공간 좌표 단위의 **반지름**입니다.
- 정수 RGB 값은 각 채널에 0–255를 사용합니다.

`rotation[:, axis]`는 예제에서 사용한 **센서 → 월드** 회전행렬의 각 열입니다. 데이터가 월드 → 센서 변환으로 저장되어 있다면 역변환한 뒤 사용해야 합니다. Rerun이 임의 데이터셋의 변환 방향을 자동으로 판별하지는 않습니다.

참고: [Points3D](https://rerun.io/docs/reference/types/archetypes/points3d), [LineStrips3D](https://rerun.io/docs/reference/types/archetypes/line_strips3d), [Arrows3D](https://rerun.io/docs/reference/types/archetypes/arrows3d).

## 3. 타임라인과 정적·동적 데이터

시간에 따라 바뀌는 데이터는 프레임마다 같은 경로에 기록하고, 변하지 않는 데이터는 `static=True`로 한 번 기록합니다. 다음 예제는 궤적은 고정하고 점군, 좌표축, 프레임 라벨은 선택 프레임에 따라 바꿉니다.

```python
import numpy as np
import rerun as rr

rr.init("timeline_example", spawn=True)

positions = np.array([[0.0, 0.0, 0.0], [0.5, 0.0, 0.0], [1.0, 0.0, 0.0]])
rr.log("world/lidar/trajectory", rr.LineStrips3D([positions], colors=[255, 255, 255]), static=True)
rr.log("world/lidar/origins", rr.Points3D(positions, colors=[255, 255, 255], radii=0.025), static=True)

for frame_index, position in enumerate(positions):
    rr.set_time("frame_index", sequence=frame_index)

    # 실제 사용 시 이 배열을 해당 프레임의 3D 점군으로 교체합니다.
    points_world = position + np.array([[0.0, 0.5, 0.0], [0.2, 0.5, 0.1]])
    rr.log("world/lidar/point_cloud", rr.Points3D(points_world))

    # 단위행렬은 예시입니다. 실제 센서→월드 회전행렬을 사용합니다.
    rotation = np.eye(3)
    rr.log(
        "world/lidar/axes",
        rr.Arrows3D(
            origins=np.tile(position, (3, 1)),
            vectors=rotation.T * 0.15,
            colors=[0, 200, 255],
            radii=0.006,
            labels=["X", "Y", "Z"],
            show_labels=True,
        ),
    )

    rr.log(
        "world/lidar/frame_label",
        rr.Points3D(
            [position + [0.0, 0.0, 0.25]],
            radii=0.0,
            labels=[f"Frame {frame_index + 1} / {len(positions)}"],
            show_labels=True,
        ),
    )
```

`rr.set_time("frame_index", sequence=frame_index)`는 현재 스레드에서 이후에 기록하는 데이터에 정수형 프레임 인덱스를 연결합니다. Viewer에서 `frame_index` 타임라인을 선택해 이동하면 각 시점의 데이터를 볼 수 있습니다. `static=True`인 원점과 궤적은 모든 시점에 표시됩니다.

기본 조회는 선택 시점 **이하에서 가장 최근에 기록된 값**을 사용합니다. 중간 프레임의 데이터가 없다면 이전 값이 남아 보일 수 있으므로, 프레임마다 갱신하거나 더 이상 표시할 데이터가 없는 시점에 빈 데이터 또는 Clear를 명시적으로 기록합니다. 동일 경로의 동일 컴포넌트에 정적 데이터와 시간별 데이터를 섞으면 정적 데이터가 시간별 값을 가릴 수 있으므로 경로를 나누는 것이 좋습니다.

`radii=0.0`은 라벨의 기준이 되는 점의 크기를 0으로 지정합니다. `show_labels=True`는 라벨을 표시하도록 요청합니다.

참고: [타임라인](https://rerun.io/docs/concepts/logging-and-ingestion/timelines), [정적 데이터](https://rerun.io/docs/concepts/logging-and-ingestion/static).

## 4. 카메라 포즈와 이미지 평면

`Pinhole`은 카메라의 해상도와 내부 파라미터를 정의하고, `Transform3D`는 카메라 좌표계의 위치와 방향을 상위 좌표계에 배치합니다. 다음 예제는 자체 생성한 이미지를 카메라 평면에 표시합니다.

```python
from io import BytesIO

import numpy as np
from PIL import Image, ImageDraw
import rerun as rr

rr.init("camera_plane_example", spawn=True)

camera_path = "world/camera"
width, height = 640, 480
fx, fy = 500.0, 500.0
cx, cy = width / 2, height / 2

rr.log(
    camera_path,
    rr.Pinhole(
        resolution=[width, height],
        focal_length=[fx, fy],
        principal_point=[cx, cy],
        camera_xyz=rr.ViewCoordinates.RDF,
        image_plane_distance=0.5,
    ),
    static=True,
)

# 회전행렬은 카메라→월드 방향입니다. 프레임마다 위치가 바뀐다면 시간별로 기록합니다.
rr.set_time("frame_index", sequence=0)
position = np.array([0.0, 0.0, 0.0])
rotation = np.eye(3)
rr.log(camera_path, rr.Transform3D(translation=position, mat3x3=rotation))

# 검은 이미지에 점을 그리고 PNG 바이트로 인코딩합니다.
projection_image = Image.new("RGB", (width, height), (0, 0, 0))
draw = ImageDraw.Draw(projection_image)
draw.ellipse((310, 230, 330, 250), fill=(255, 100, 30))
png = BytesIO()
projection_image.save(png, format="PNG")
rr.log(
    f"{camera_path}/image",
    rr.EncodedImage(contents=png.getvalue(), media_type="image/png"),
)
```

`resolution`은 `[너비, 높이]`, `focal_length`는 `[fx, fy]`, `principal_point`는 `[cx, cy]`입니다. 초점거리와 주점은 픽셀 좌표 단위를 사용합니다. `rr.ViewCoordinates.RDF`는 카메라의 X·Y·Z축을 오른쪽·아래·앞 방향으로 지정합니다. `image_plane_distance`는 3D 공간에서 이미지 평면까지의 표시 거리입니다.

파일에 저장된 JPG나 PNG를 그대로 기록할 때는 `rr.EncodedImage(path="image.jpg")`를 사용할 수 있습니다. 위 예제처럼 메모리에서 생성한 이미지는 PNG로 인코딩하고 `contents`와 `media_type`을 전달할 수 있습니다. 이미지가 카메라 평면에 나타나려면 `Pinhole` 엔티티의 자식 경로에 기록해야 합니다.

`Pinhole`은 카메라 투영 관계를 기록하는 API입니다. 사용 중인 데이터셋의 왜곡 보정, 월드→카메라 변환, 픽셀 색상 샘플링을 이 API가 대신 계산해 주는 것으로 가정하면 안 됩니다. 원본의 왜곡된 이미지에 점을 정렬하려면 해당 카메라 모델에 맞는 투영 계산이 필요합니다.

참고: [Pinhole](https://rerun.io/docs/reference/types/archetypes/pinhole), [Transform3D](https://rerun.io/docs/reference/types/archetypes/transform3d), [EncodedImage](https://rerun.io/docs/reference/types/archetypes/encoded_image).

## 5. RGB 색상을 가진 2D 투영점

`Points2D`는 **이미 계산된** 2D 좌표와 점별 색상을 표시합니다. 다음 예제에서는 카메라 투영 결과를 가상의 픽셀 좌표로 준비합니다. 실제 프로젝트에서는 데이터의 좌표 변환, 카메라 내부 파라미터 및 왜곡 모델을 사용해 `projected`를 계산해야 합니다.

```python
import numpy as np
import rerun as rr
import rerun.blueprint as rrb

rr.init("colored_projection_example", spawn=True)

width, height = 640, 480
# 예시 RGB 이미지: 실제 사용 시 원본 이미지를 RGB 배열로 읽어옵니다.
image_rgb = np.zeros((height, width, 3), dtype=np.uint8)
image_rgb[:, :width // 2] = [255, 80, 40]
image_rgb[:, width // 2:] = [40, 180, 255]

# 투영 결과 (u, v), 실수형 픽셀 좌표
projected = np.array([[100.2, 120.4], [330.1, 200.6], [639.8, 479.7]])

# 범위 밖이나 비유한 좌표를 먼저 제거합니다.
valid = (
    np.isfinite(projected).all(axis=1)
    & (projected[:, 0] >= 0) & (projected[:, 0] < width)
    & (projected[:, 1] >= 0) & (projected[:, 1] < height)
)
projected = projected[valid]

# 색상 조회에만 최근접 정수 픽셀을 사용하고, 이미지 경계에 제한합니다.
pixels = np.rint(projected).astype(int)
pixels[:, 0] = np.clip(pixels[:, 0], 0, width - 1)
pixels[:, 1] = np.clip(pixels[:, 1], 0, height - 1)
colors = image_rgb[pixels[:, 1], pixels[:, 0]]  # 배열 인덱스는 [v, u]

rr.log(
    "projection/lidar0",
    rr.Points2D(positions=projected, colors=colors, radii=rr.Radius.ui_points(2.0)),
)
rr.send_blueprint(
    rrb.Blueprint(
        rrb.Spatial2DView(
            origin="/projection",
            background=[0, 0, 0],
            visual_bounds=rrb.VisualBounds2D(x_range=[0, width], y_range=[0, height]),
        ),
        auto_views=False,
        auto_layout=False,
    )
)
```

점은 원래 실수 좌표 `projected`에 표시하고, 색상만 반올림한 `pixels`로 읽습니다. 점과 색상의 배열 순서 및 개수를 일치시켜야 합니다. `np.rint`는 가장 가까운 정수로 반올림하며 정확히 중간인 값은 짝수 쪽으로 처리합니다. 이미지 경계 근처에서 반올림한 결과가 범위를 벗어날 수 있어 `clip`이 필요합니다.

실제 JPG는 Pillow로 `np.asarray(Image.open(path).convert("RGB"))` 형태로 읽을 수 있습니다. OpenCV로 읽는다면 BGR을 RGB로 바꾼 후 색상을 추출해야 합니다. 두 LiDAR를 함께 표시하려면 같은 카메라 이미지에서 각각 색상을 샘플링하고 `projection/lidar0`, `projection/lidar1`처럼 별도 경로에 기록하면 됩니다.

`rr.Radius.ui_points(2.0)`은 **화면 UI 포인트 단위** 반지름입니다. 이미지에 직접 원을 그릴 때 사용하는 원본 이미지 **픽셀 단위** 반지름과 별개입니다. 2D 뷰의 `visual_bounds`는 지정된 좌표 범위를 보이도록 설정하며, 뷰와 이미지의 종횡비에 따라 여백이 생길 수 있습니다.

참고: [Points2D](https://rerun.io/docs/reference/types/archetypes/points2d), [Spatial2DView](https://rerun.io/docs/reference/types/views/spatial2d_view).

## 6. 3D·투영·원본 뷰와 카메라 탭 구성

다음 예제는 3D 장면, 검은 배경의 2D 투영점, 원본 이미지를 한 화면에 배치하고 카메라별 탭을 만듭니다. 예제 데이터는 직접 생성하므로 외부 이미지가 필요 없습니다.

```python
from io import BytesIO

import numpy as np
from PIL import Image, ImageDraw
import rerun as rr
import rerun.blueprint as rrb

rr.init("camera_tabs_example", spawn=True)
width, height = 640, 480
camera_ids = ["camera0", "camera1"]
rr.set_time("frame_index", sequence=0)

rr.log("world/points", rr.Points3D([[0, 0, 2], [0.3, 0.2, 2]], radii=0.03))

for index, camera_id in enumerate(camera_ids):
    camera_path = f"world/camera_views/{camera_id}"
    rr.log(
        camera_path,
        rr.Pinhole(
            resolution=[width, height], focal_length=[500, 500],
            principal_point=[width / 2, height / 2],
            camera_xyz=rr.ViewCoordinates.RDF, image_plane_distance=0.5,
        ),
        static=True,
    )
    rr.log(camera_path, rr.Transform3D(translation=[index, 0, 0], mat3x3=np.eye(3)))

    original = Image.new("RGB", (width, height), (40, 80, 120))
    original_png = BytesIO()
    original.save(original_png, format="PNG")
    rr.log(f"camera_originals/{camera_id}",
           rr.EncodedImage(contents=original_png.getvalue(), media_type="image/png"))

    projected = np.array([[200.0, 150.0], [400.0, 300.0]])
    colors = np.array([[255, 100, 30], [30, 200, 255]], dtype=np.uint8)
    rr.log(f"camera_projections/{camera_id}/lidar0",
           rr.Points2D(projected, colors=colors, radii=rr.Radius.ui_points(2.0)))

    # 3D 이미지 평면용 점은 별도 이미지에 직접 그립니다.
    plane = Image.new("RGB", (width, height), (0, 0, 0))
    draw = ImageDraw.Draw(plane)
    for (u, v), color in zip(projected, colors):
        x, y = int(u), int(v)
        draw.ellipse((x - 12, y - 12, x + 12, y + 12),
                     fill=tuple(int(channel) for channel in color))
    png = BytesIO()
    plane.save(png, format="PNG")
    rr.log(f"{camera_path}/image", rr.EncodedImage(contents=png.getvalue(), media_type="image/png"))

tabs = []
for camera_id in camera_ids:
    camera_path = f"/world/camera_views/{camera_id}"
    tabs.append(
        rrb.Horizontal(
            rrb.Spatial3DView(
                origin="/world",
                name="3D World",
                contents=["+ /world/**", "- /world/camera_views/**", f"+ {camera_path}/**"],
            ),
            rrb.Vertical(
                rrb.Spatial2DView(
                    origin=f"/camera_projections/{camera_id}",
                    name="LiDAR Projection",
                    background=[0, 0, 0],
                    visual_bounds=rrb.VisualBounds2D(x_range=[0, width], y_range=[0, height]),
                ),
                rrb.Spatial2DView(origin=f"/camera_originals/{camera_id}", name="Original RGB"),
            ),
            name=camera_id,
        )
    )

rr.send_blueprint(rrb.Blueprint(rrb.Tabs(*tabs), auto_views=False, auto_layout=False))
```

이 예제의 이미지와 점은 레이아웃을 보여주기 위한 가상 데이터입니다. 실제 데이터에서 점별 RGB 색상을 얻으려면 5절의 샘플링을 적용합니다. 여러 프레임을 기록하려면 각 프레임에 대해 `rr.set_time()`을 호출하고 같은 엔티티 경로에 새 데이터와 변환을 기록합니다.

- `Spatial3DView`: 3D 장면을 표시합니다. `contents`의 포함·제외 규칙은 전체 월드에서 카메라 이미지 평면들을 제외한 후 현재 탭의 카메라만 다시 포함합니다.
- `Spatial2DView`: 투영점 또는 원본 이미지를 표시합니다. 각 뷰의 `origin`을 서로 다른 경로로 지정하면 원본과 투영점이 겹치지 않습니다.
- `Horizontal`, `Vertical`, `Tabs`: 뷰를 좌우·상하·탭으로 배치합니다.
- `rr.send_blueprint(...)`: 구성한 뷰와 배치를 Viewer에 전달합니다. `auto_views=False`, `auto_layout=False`는 지정한 구성에 대한 자동 뷰 생성과 자동 배치를 끕니다.

카메라를 여섯 대 표시하려면 `camera_ids`에 여섯 ID를 넣고 각 ID에 해당하는 **실제** 카메라 파라미터, 변환, 이미지 및 투영점을 기록하면 됩니다. 각 카메라의 2D 좌표 범위가 다르다면 탭마다 해당 카메라의 너비와 높이로 `visual_bounds`를 설정합니다.

참고: [공식 뷰 목록](https://rerun.io/docs/reference/types/views), [Spatial2DView](https://rerun.io/docs/reference/types/views/spatial2d_view).

## 7. 작업별로 찾기

| 원하는 작업 | 사용할 Rerun API | 참고 절 |
| --- | --- | --- |
| Viewer 실행과 기록 | `rr.init`, `rr.log` | 1 |
| 3D 점군과 포즈 원점 | `rr.Points3D` | 2, 3 |
| 이동 궤적 | `rr.LineStrips3D` | 2 |
| XYZ 화살표와 라벨 | `rr.Arrows3D` | 2, 3 |
| 프레임 전환 | `rr.set_time`, `static=True` | 3 |
| 프레임 텍스트 라벨 | `rr.Points3D(labels=..., show_labels=True)` | 3 |
| 카메라 모델과 포즈 | `rr.Pinhole`, `rr.Transform3D` | 4 |
| JPG/PNG 및 3D 이미지 평면 | `rr.EncodedImage` | 4, 6 |
| 점별 RGB 색상의 2D 투영 | `rr.Points2D`, `rr.Radius.ui_points` | 5 |
| 뷰, 배경, 범위, 탭 | `rrb.Spatial2DView`, `Spatial3DView`, `VisualBounds2D`, `Horizontal`, `Vertical`, `Tabs`, `Blueprint` | 5, 6 |
