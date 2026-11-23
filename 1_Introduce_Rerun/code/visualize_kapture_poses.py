
from collections import defaultdict
from io import BytesIO
from pathlib import Path
import csv

import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial.transform import Rotation
import rerun as rr
import rerun.blueprint as rrb


# 1. 사용자 설정 — 경로, 프레임 범위, 표시 스타일은 이 영역에서 수정한다.
# 데이터셋 경로 (스크립트 위치 기준)
DATA_DIR = Path(__file__).resolve().parents[2] / "dataset"  # 데이터셋 최상위 폴더

CAMERA_FILE = DATA_DIR / "Mapping_GangnamStation_B2/B2/release/mapping/sensors/trajectories.txt"  # 카메라 포즈 파일
LIDAR_FILE = DATA_DIR / "LiDAR_GangnamStation_B2/B2/release/mapping_lidar_only/sensors/trajectories.txt"  # LiDAR 포즈 파일
LIDAR_RECORDS_FILE = LIDAR_FILE.parent / "records_lidar.txt"  # 시각·센서별 LiDAR 점군 경로 목록
CAMERA_RECORDS_FILE = CAMERA_FILE.parent / "records_camera.txt"  # 시각·센서별 원본 이미지 경로 목록
CAMERA_SENSORS_FILE = CAMERA_FILE.parent / "sensors.txt"  # 카메라 해상도·내부 파라미터·왜곡 계수 파일

# 프레임 범위와 Camera–LiDAR 동기화 허용 오차
SESSION_1_SAMPLES = 372  # 첫 번째 세션의 전체 측정 프레임 수
START_INDEX = 0  # 시각화를 시작할 데이터셋 인덱스 (0부터 시작)
NUM_SAMPLES = SESSION_1_SAMPLES // 8  # 표시할 프레임 수 (현재 세션의 1/8, 정수 나눗셈)
MAX_TIMESTAMP_OFFSET_SECONDS = 0.1  # 대응하는 Camera–LiDAR 시각 차이의 허용 한계 (초)
EXPECTED_CAMERA_COUNT = 6  # 데이터 로딩 시 확인할 카메라 수
EXPECTED_LIDAR_COUNT = 2  # 데이터 로딩 시 확인할 LiDAR 수

# Rerun 실행 및 뷰 표시 이름
APPLICATION_ID = "gangnam_b2_session1_8_sensors_10_poses"  # Rerun 애플리케이션 식별자
SPAWN_VIEWER = True  # 실행 시 Rerun Viewer를 자동으로 열지 여부
TIMELINE_NAME = "frame_index"  # 프레임 선택에 사용할 타임라인 이름
WORLD_VIEW_NAME = "3D World"  # 왼쪽 3D 뷰 제목
PROJECTION_VIEW_NAME = "LiDAR Projection"  # 오른쪽 위 LiDAR 투영 뷰 제목
ORIGINAL_RGB_VIEW_NAME = "Original RGB"  # 오른쪽 아래 원본 이미지 뷰 제목
AUTO_VIEWS = False  # Rerun의 자동 뷰 생성 허용 여부
AUTO_LAYOUT = False  # Rerun의 자동 레이아웃 배치 허용 여부

# 포즈 원점과 궤적 (길이·반지름은 월드 좌표 단위)
CAMERA_ORIGIN_COLOR = [255, 105, 180]  # 카메라 포즈 원점 색상 (RGB, 분홍색)
LIDAR_ORIGIN_COLOR = [255, 255, 255]  # LiDAR 포즈 원점 색상 (RGB, 흰색)
CAMERA_ORIGIN_RADIUS = 0.025  # 카메라 포즈 원점 구의 반지름 (월드 좌표 단위)
LIDAR_ORIGIN_RADIUS = 0.025  # LiDAR 포즈 원점 구의 반지름 (월드 좌표 단위)
TRAJECTORY_COLOR = [255, 255, 255]  # 센서 이동 궤적 색상 (RGB, 흰색)
TRAJECTORY_RADIUS = 0.0035  # 센서 이동 궤적 선의 반지름 (월드 좌표 단위)

# Camera 좌표축
CAMERA_AXIS_LENGTH = 0.25  # 카메라 좌표축 화살표 길이 (월드 좌표 단위)
CAMERA_AXIS_RADIUS = 0.012  # 카메라 좌표축 화살표의 반지름 (월드 좌표 단위)
AXIS_COLORS = np.array([  # 카메라 X·Y·Z축의 RGB 색상
    [255, 0, 0],   # X축: 빨간색
    [0, 255, 0],   # Y축: 초록색
    [0, 0, 255],   # Z축: 파란색
], dtype=np.uint8)

# 선택된 프레임의 LiDAR 좌표축
LIDAR_AXIS_LENGTH = 0.15  # 선택된 LiDAR 좌표축 화살표 길이 (월드 좌표 단위)
LIDAR_AXIS_RADIUS = 0.006  # LiDAR 좌표축 화살표의 반지름 (월드 좌표 단위)
LIDAR_AXIS_COLORS = {  # LiDAR 센서별 XYZ축 공통 색상 (RGB)
    "lidar0": [0, 200, 255],  # lidar0 좌표축: 청록색
    "lidar1": [255, 80, 200],  # lidar1 좌표축: 자홍색
}
LIDAR_AXIS_LABELS = ["X", "Y", "Z"]  # LiDAR의 X·Y·Z축에 표시할 이름 (순서 유지)
SHOW_LIDAR_AXIS_LABELS = True  # LiDAR 좌표축 이름 표시 여부

# 투영점 크기와 배경, 3D 카메라 이미지 평면 거리
PROJECTION_2D_POINT_RADIUS_UI = 2.0  # 2D 투영점 반지름 (화면 UI 포인트 단위)
PROJECTION_3D_POINT_RADIUS_PX = 12  # 3D 이미지 평면에 그릴 투영점 반지름 (원본 이미지 픽셀)
PROJECTION_BACKGROUND_COLOR = [0, 0, 0]  # 2D 투영 뷰와 3D 투영 이미지 배경색 (RGB, 검은색)
CAMERA_IMAGE_PLANE_DISTANCE = 0.5  # 카메라 원점에서 3D 이미지 평면까지의 거리 (월드 좌표 단위)
ACCUMULATED_FALLBACK_COLOR = [128, 128, 128]  # 카메라에서 보이지 않는 누적 점의 RGB 색상

# 선택 프레임 라벨: 기준 센서, 월드 좌표 오프셋, 표시 형식
FRAME_LABEL_SENSOR_ID = "lidar0"  # 현재 프레임 라벨의 위치 기준 LiDAR 센서 ID
FRAME_LABEL_OFFSET = [0.0, 0.0, 0.25]  # 기준 센서 위치에서 라벨까지의 월드 X·Y·Z 오프셋
FRAME_LABEL_FORMAT = "Frame {frame_number} / {num_samples} | Dataset Index: {frame_index}"  # 프레임 라벨 형식 (중괄호 변수명 유지)
SHOW_FRAME_LABEL = True  # 현재 프레임 라벨 표시 여부


# 2. trajectories.txt 읽기
def read_sensor_csv(path):
    """센서 CSV에서 빈 줄과 주석을 제외한 행을 읽는다."""
    with path.open("r", encoding="utf-8") as file:
        yield from csv.reader(
            (line for line in file if line.strip() and not line.lstrip().startswith("#")),
            skipinitialspace=True,
        )


def load_kapture_trajectories(path):
    """Kapture 포즈를 {타임스탬프: {센서 ID: (쿼터니언, 이동 벡터)}}로 읽는다."""
    if not path.is_file():
        raise FileNotFoundError(path)

    poses = defaultdict(dict)

    for row in read_sensor_csv(path):
        # 각 행은 시간, 센서 ID, 쿼터니언 4개, 이동 벡터 3개로 구성된다.
        if len(row) != 9:
            raise ValueError(f"Invalid row: {row}")

        timestamp = int(row[0])
        sensor_id = row[1].strip()

        qw, qx, qy, qz, tx, ty, tz = map(float, row[2:])

        # 같은 시각에 같은 센서의 포즈가 두 번 기록되면 중단한다.
        if sensor_id in poses[timestamp]:
            raise ValueError(f"Duplicate pose: {sensor_id}, {timestamp}")

        quaternion = np.array([qw, qx, qy, qz])
        translation = np.array([tx, ty, tz])
        poses[timestamp][sensor_id] = (quaternion, translation)

    return poses


def load_sensor_records(path):
    """타임스탬프와 센서 ID에 대응하는 센서 데이터 경로를 읽는다."""
    records = defaultdict(dict)
    for timestamp, sensor_id, record_path in read_sensor_csv(path):
        records[int(timestamp)][sensor_id.strip()] = (
            path.parent / "records_data" / record_path.strip()
        )
    return records


def load_lidar_points(path):
    """이 데이터셋의 binary float32 XYZ PCD를 추가 패키지 없이 읽는다."""
    with path.open("rb") as file:
        header = {}
        while True:
            line = file.readline()
            if not line:
                raise ValueError(f"Incomplete PCD header: {path}")
            parts = line.decode("ascii").strip().split()
            if not parts or parts[0].startswith("#"):
                continue
            header[parts[0].upper()] = parts[1:]
            if parts[0].upper() == "DATA":
                break

        if (header.get("FIELDS") != ["x", "y", "z"]
                or header.get("SIZE") != ["4", "4", "4"]
                or header.get("TYPE") != ["F", "F", "F"]
                or header.get("COUNT", ["1", "1", "1"]) != ["1", "1", "1"]
                or header.get("DATA") != ["binary"]):
            raise ValueError(f"Unsupported PCD format: {path}")
        point_count = int(header["POINTS"][0])
        # 헤더에 명시된 점만 읽는다. 일부 파일에는 끝에 추가 바이트가 있다.
        points = np.frombuffer(file.read(point_count * 12), dtype="<f4")
        if points.size != point_count * 3:
            raise ValueError(f"Unexpected PCD data size: {path}")
        return points.reshape(-1, 3)


def load_camera_intrinsics(path):
    """카메라별 OPENCV 내부 파라미터와 왜곡 계수를 읽는다."""
    intrinsics = {}
    for row in read_sensor_csv(path):
        if row[2].strip() == "camera" and row[3].strip() == "OPENCV":
            intrinsics[row[0].strip()] = np.asarray(row[4:14], dtype=float)
    return intrinsics


def project_to_camera(points_world, pose, intrinsics, *, return_correspondence=False):
    """월드 점을 원본 이미지에 투영하며 OpenCV의 4계수 왜곡을 적용한다."""
    width, height, fx, fy, cx, cy, k1, k2, p1, p2 = intrinsics
    position, rotation = sensor_pose_in_world(*pose)
    points = (points_world - position) @ rotation
    valid = np.isfinite(points).all(axis=1) & (points[:, 2] > 0)
    indices = np.flatnonzero(valid)
    points = points[valid]
    x, y = points[:, 0] / points[:, 2], points[:, 1] / points[:, 2]
    r2 = x * x + y * y
    radial = 1 + k1 * r2 + k2 * r2 * r2
    u = fx * (x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)) + cx
    v = fy * (y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y) + cy
    inside = np.isfinite(u) & np.isfinite(v) & (u >= 0) & (u < width) & (v >= 0) & (v < height)
    projected = np.column_stack((u[inside], v[inside]))
    if return_correspondence:
        return projected, indices[inside], points[inside, 2]
    return projected


def sample_projection_colors(projected, image_rgb):
    """투영 순서를 유지하며 최근접 픽셀 좌표와 RGB 색상을 반환한다."""
    height, width = image_rgb.shape[:2]
    pixels = np.rint(projected).astype(int)
    pixels[:, 0] = np.clip(pixels[:, 0], 0, width - 1)
    pixels[:, 1] = np.clip(pixels[:, 1], 0, height - 1)
    return pixels, image_rgb[pixels[:, 1], pixels[:, 0]]


def draw_projection_points(draw, pixels, colors, radius):
    """3D 이미지 평면에 사용할 투영점을 채워진 원으로 그린다."""
    for (x, y), color in zip(pixels, colors):
        draw.ellipse(
            (int(x) - radius, int(y) - radius, int(x) + radius, int(y) + radius),
            fill=tuple(int(channel) for channel in color),
        )


def log_camera_frame(sensor_id, pose, intrinsics, image_file, world_clouds, map_colors, map_scores):
    """한 프레임의 카메라 포즈, 원본 RGB, 2D 투영과 3D 투영 이미지를 기록한다."""
    camera_path = f"world/camera_views/{sensor_id}"
    position, rotation = sensor_pose_in_world(*pose)
    rr.log(camera_path, rr.Transform3D(translation=position, mat3x3=rotation))
    rr.log(f"camera_originals/{sensor_id}", rr.EncodedImage(path=image_file))

    with Image.open(image_file) as image:
        image_rgb = np.asarray(image.convert("RGB"))
    height, width = image_rgb.shape[:2]
    projection_image = Image.new("RGB", (width, height), tuple(PROJECTION_BACKGROUND_COLOR))
    projection_draw = ImageDraw.Draw(projection_image)
    observations = []
    for lidar_id, points_world in world_clouds.items():
        projected, indices, depths = project_to_camera(
            points_world, pose, intrinsics, return_correspondence=True,
        )
        pixels, colors = sample_projection_colors(projected, image_rgb)
        rr.log(
            f"camera_projections/{sensor_id}/{lidar_id}",
            rr.Points2D(projected, colors=colors, radii=rr.Radius.ui_points(PROJECTION_2D_POINT_RADIUS_UI)),
        )
        draw_projection_points(projection_draw, pixels, colors, PROJECTION_3D_POINT_RADIUS_PX)
        observations.append((lidar_id, projected, indices, depths, pixels, colors))

    # 두 LiDAR의 같은 픽셀 투영 중 가장 가까운 점만 색상 후보로 사용한다.
    depth_buffer = np.full(height * width, np.inf)
    for _, _, _, depths, pixels, _ in observations:
        np.minimum.at(depth_buffer, pixels[:, 1] * width + pixels[:, 0], depths)
    cx, cy = intrinsics[4:6]
    for lidar_id, projected, indices, depths, pixels, colors in observations:
        visible = depths == depth_buffer[pixels[:, 1] * width + pixels[:, 0]]
        scores = ((projected[:, 0] - cx) / width) ** 2 + ((projected[:, 1] - cy) / height) ** 2
        use = visible & (scores < map_scores[lidar_id][indices])
        chosen = indices[use]
        map_scores[lidar_id][chosen] = scores[use]
        map_colors[lidar_id][chosen] = colors[use]

    png = BytesIO()
    projection_image.save(png, format="PNG")
    rr.log(f"{camera_path}/image", rr.EncodedImage(contents=png.getvalue(), media_type="image/png"))


def camera_blueprint(camera_ids, camera_intrinsics, lidar_ids):
    """카메라별 3D, 투영, 원본 이미지 뷰를 하나의 탭으로 묶는다."""
    tabs = []
    for sensor_id in camera_ids:
        camera_path = f"/world/camera_views/{sensor_id}"
        width, height = camera_intrinsics[sensor_id][:2]
        tabs.append(rrb.Horizontal(
            rrb.Spatial3DView(
                origin="/world", name=WORLD_VIEW_NAME,
                contents=["+ /world/**", "- /world/accumulated_map/**", "- /world/camera_views/**", f"+ {camera_path}/**"],
            ),
            rrb.Vertical(
                rrb.Spatial2DView(
                    origin=f"/camera_projections/{sensor_id}", name=PROJECTION_VIEW_NAME,
                    background=PROJECTION_BACKGROUND_COLOR,
                    visual_bounds=rrb.VisualBounds2D(x_range=[0, width], y_range=[0, height]),
                ),
                rrb.Spatial2DView(origin=f"/camera_originals/{sensor_id}", name=ORIGINAL_RGB_VIEW_NAME),
            ),
            name=sensor_id,
        ))
    # 누적 점군과 기존 LiDAR 궤적만 별도의 탭에 표시한다.
    tabs.append(rrb.Vertical(
        rrb.Spatial3DView(
            origin="/world", name="Accumulated 3D Point Cloud",
            contents=["+ /world/accumulated_map/**"] + [
                f"+ /world/lidars/{sensor_id}/trajectory" for sensor_id in lidar_ids
            ],
        ),
        name="Accumulated Map",
    ))
    return rrb.Blueprint(rrb.Tabs(*tabs), auto_views=AUTO_VIEWS, auto_layout=AUTO_LAYOUT)


# 3. World -> Sensor를 Sensor -> World로 변환
def sensor_pose_in_world(quaternion, translation):
    """World → Sensor 변환을 뒤집어 월드 좌표의 센서 위치와 방향을 반환한다."""
    qw, qx, qy, qz = quaternion

    # 파일은 (w, x, y, z) 순서이고 SciPy는 (x, y, z, w) 순서를 사용한다.
    R_sensor_from_world = Rotation.from_quat(
        [qx, qy, qz, qw]
    ).as_matrix()

    # 역변환은 회전행렬의 전치와 -R^T t로 구한다.
    R_world_from_sensor = R_sensor_from_world.T

    position_world = (
        -R_world_from_sensor @ translation
    )

    return position_world, R_world_from_sensor


# 4. 센서 하나의 선택된 포즈들을 시각화
def draw_sensor(sensor_id, category, pose_records):
    """센서의 이동 경로, 포즈 원점, 로컬 좌표축을 Rerun에 기록한다."""
    positions = []
    arrow_origins = []
    arrow_vectors = []
    arrow_colors = []

    # 각 포즈를 월드 좌표계로 변환하고 선과 화살표에 사용할 데이터를 모은다.
    for quaternion, translation in pose_records:
        position, R = sensor_pose_in_world(
            quaternion, translation
        )

        positions.append(position)

        # 센서 로컬 X/Y/Z축을 World 좌표계로 표현
        if category == "cameras":
            for axis in range(3):
                arrow_origins.append(position)
                arrow_vectors.append(
                    R[:, axis] * CAMERA_AXIS_LENGTH
                )
                arrow_colors.append(AXIS_COLORS[axis])

    positions = np.asarray(positions)

    # 센서별 엔티티 경로 아래에 정적 시각화 요소를 기록한다.
    entity = f"world/{category}/{sensor_id}"

    # 같은 센서의 연속 Pose를 흰색 선으로 연결
    rr.log(
        f"{entity}/trajectory",
        rr.LineStrips3D(
            [positions],
            colors=TRAJECTORY_COLOR,
            radii=TRAJECTORY_RADIUS,
        ),
        static=True,
    )

    # 포즈 원점은 카메라는 핑크색, LiDAR는 흰색 점으로 표시한다.
    origin_color = CAMERA_ORIGIN_COLOR if category == "cameras" else LIDAR_ORIGIN_COLOR
    origin_radius = CAMERA_ORIGIN_RADIUS if category == "cameras" else LIDAR_ORIGIN_RADIUS
    rr.log(
        f"{entity}/origins",
        rr.Points3D(
            positions,
            colors=origin_color,
            radii=origin_radius,
        ),
        static=True,
    )

    # 각 Pose의 X, Y, Z 방향 표시
    if category == "cameras":
        rr.log(
            f"{entity}/axes",
            rr.Arrows3D(
                origins=np.asarray(arrow_origins),
                vectors=np.asarray(arrow_vectors),
                colors=np.asarray(arrow_colors),
                radii=CAMERA_AXIS_RADIUS,
            ),
            static=True,
        )

    print(f"{category}/{sensor_id}: {len(positions)} poses")


# 5. 전체 실행
def main():
    # 카메라와 LiDAR의 포즈를 각각 읽는다.
    cameras = load_kapture_trajectories(CAMERA_FILE)
    lidars = load_kapture_trajectories(LIDAR_FILE)
    lidar_records = load_sensor_records(LIDAR_RECORDS_FILE)
    camera_records = load_sensor_records(CAMERA_RECORDS_FILE)
    camera_intrinsics = load_camera_intrinsics(CAMERA_SENSORS_FILE)

    # 첫 번째 세션의 측정 시간
    camera_times = sorted(cameras)[:SESSION_1_SAMPLES]
    lidar_times = sorted(lidars)[:SESSION_1_SAMPLES]

    # 설정한 시작 인덱스부터 NUM_SAMPLES개를 선택한다.
    stop = START_INDEX + NUM_SAMPLES

    if len(camera_times) < stop or len(lidar_times) < stop:
        raise ValueError("Not enough samples")

    camera_times = camera_times[START_INDEX:stop]
    lidar_times = lidar_times[START_INDEX:stop]

    # Camera/LiDAR는 완전히 같은 timestamp가 아니므로
    # 동일한 순서의 측정 시점을 대응시키고 최대 시간 차이를 초 단위로 확인한다.
    max_offset = max(
        abs(tc - tl) / 1_000_000
        for tc, tl in zip(camera_times, lidar_times)
    )

    if max_offset > MAX_TIMESTAMP_OFFSET_SECONDS:
        raise ValueError(
            f"Timestamp mismatch: {max_offset:.3f} s"
        )

    # 첫 선택 시점의 센서 수를 확인한다.
    camera_ids = sorted(cameras[camera_times[0]])
    lidar_ids = sorted(lidars[lidar_times[0]])

    if len(camera_ids) != EXPECTED_CAMERA_COUNT or len(lidar_ids) != EXPECTED_LIDAR_COUNT:
        raise ValueError(f"Expected {EXPECTED_CAMERA_COUNT} cameras and {EXPECTED_LIDAR_COUNT} LiDARs")

    # Rerun 뷰어를 실행하고 각 센서의 선택된 포즈를 기록한다.
    rr.init(
        APPLICATION_ID,
        spawn=SPAWN_VIEWER,
    )
    rr.send_blueprint(camera_blueprint(camera_ids, camera_intrinsics, lidar_ids))

    # 카메라의 내부 파라미터는 프레임에 관계없이 동일하다.
    for sensor_id in camera_ids:
        width, height, fx, fy, cx, cy, *_ = camera_intrinsics[sensor_id]
        rr.log(
            f"world/camera_views/{sensor_id}",
            rr.Pinhole(
                resolution=[width, height], focal_length=[fx, fy],
                principal_point=[cx, cy], camera_xyz=rr.ViewCoordinates.RDF,
                image_plane_distance=CAMERA_IMAGE_PLANE_DISTANCE,
            ),
            static=True,
        )

    # Camera 포즈
    for sensor_id in camera_ids:
        samples = [
            cameras[ts][sensor_id]
            for ts in camera_times
        ]
        draw_sensor(sensor_id, "cameras", samples)

    # LiDAR 포즈
    for sensor_id in lidar_ids:
        samples = [
            lidars[ts][sensor_id]
            for ts in lidar_times
        ]
        draw_sensor(sensor_id, "lidars", samples)

    # 같은 엔티티에 프레임별 점군을 기록해 타임라인 이동 시 교체되도록 한다.
    for frame_number, timestamp in enumerate(lidar_times, start=1):
        frame_index = START_INDEX + frame_number - 1
        rr.set_time(TIMELINE_NAME, sequence=frame_index)

        world_clouds = {}
        for sensor_id in lidar_ids:
            points_local = load_lidar_points(lidar_records[timestamp][sensor_id])
            position, rotation = sensor_pose_in_world(*lidars[timestamp][sensor_id])
            rr.log(
                f"world/lidars/{sensor_id}/axes",
                rr.Arrows3D(
                    origins=np.tile(position, (3, 1)),
                    vectors=rotation.T * LIDAR_AXIS_LENGTH,
                    colors=LIDAR_AXIS_COLORS[sensor_id],
                    radii=LIDAR_AXIS_RADIUS,
                    labels=LIDAR_AXIS_LABELS,
                    show_labels=SHOW_LIDAR_AXIS_LABELS,
                ),
            )
            points_world = points_local @ rotation.T + position
            world_clouds[sensor_id] = points_world
            rr.log(f"world/lidars/{sensor_id}/point_cloud", rr.Points3D(points_world))

        # 같은 프레임의 카메라 포즈, 원본 이미지 및 두 LiDAR 투영을 기록한다.
        map_colors = {sensor_id: np.full((len(points), 3), ACCUMULATED_FALLBACK_COLOR, dtype=np.uint8)
                      for sensor_id, points in world_clouds.items()}
        map_scores = {sensor_id: np.full(len(points), np.inf) for sensor_id, points in world_clouds.items()}
        camera_timestamp = camera_times[frame_number - 1]
        for sensor_id in camera_ids:
            log_camera_frame(
                sensor_id,
                cameras[camera_timestamp][sensor_id],
                camera_intrinsics[sensor_id],
                camera_records[camera_timestamp][sensor_id],
                world_clouds,
                map_colors,
                map_scores,
            )

        # 각 스캔은 원래 월드 좌표와 카메라 색상으로 프레임당 한 번만 기록한다.
        for sensor_id, points_world in world_clouds.items():
            rr.log(
                f"world/accumulated_map/{sensor_id}/scan_{frame_index:04d}",
                rr.Points3D(points_world, colors=map_colors[sensor_id]),
            )

        # 정적 포즈 원점과 별도로 기준 센서 근처에 현재 프레임 라벨을 표시한다.
        label_position, _ = sensor_pose_in_world(*lidars[timestamp][FRAME_LABEL_SENSOR_ID])
        rr.log(
            f"world/lidars/{FRAME_LABEL_SENSOR_ID}/frame_label",
            rr.Points3D(
                [label_position + np.asarray(FRAME_LABEL_OFFSET)],
                radii=0.0,
                labels=[FRAME_LABEL_FORMAT.format(
                    frame_number=frame_number, num_samples=NUM_SAMPLES, frame_index=frame_index,
                )],
                show_labels=SHOW_FRAME_LABEL,
            ),
        )

    # 선택한 범위와 기록한 포즈 수, 센서 간 최대 시간 차이를 출력한다.
    print(f"Selected indices: {START_INDEX}..{stop - 1}")
    print(f"Total poses: {(len(camera_ids) + len(lidar_ids)) * NUM_SAMPLES}")
    print(f"Maximum time offset: {max_offset * 1000:.1f} ms")


if __name__ == "__main__":
    main()
