// Reference dependencies and reuse notes:
// - C++17; Rerun C++ SDK, Eigen3, and OpenCV core, imgcodecs, and imgproc.
// - Define KAPTURE_DATASET as the default dataset root and KAPTURE_BLUEPRINT as
//   the path to the Rerun blueprint file (code/kapture_views.rbl in this project).
// - Dataset paths are relative to the root: Mapping_GangnamStation_B2/B2/release/
//   mapping/sensors and LiDAR_GangnamStation_B2/B2/release/mapping_lidar_only/sensors.
//   These contain trajectories.txt, camera/LiDAR records, sensors.txt (camera),
//   and records_data files referenced by the records. Timestamps use microseconds.
// - The constants below select 46 of the first 372 samples, a 0.1 s maximum
//   camera/LiDAR offset, sensor IDs, rendering dimensions, and Rerun entity setup.
// - Pose stores sensor-to-world rotation and world position; Intrinsics stores
//   OpenCV camera parameters; Cloud stores world points and color selection state;
//   Observation stores a projected point, pixel, depth, and image color.
// - All helpers and types are in an anonymous namespace. Adapt paths, sensor count,
//   calibration, constants and blueprint when reusing with a different dataset.

#include <rerun.hpp>
#include <Eigen/Geometry>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
namespace fs = std::filesystem;
using Vec3 = Eigen::Vector3d;
using Timestamp = std::int64_t;
template <typename T> using SensorTable = std::map<Timestamp, std::map<std::string, T>>;

// Frame range and allowed time offset for the first dataset session.
constexpr int session_samples = 372;
constexpr int start_index = 0;
constexpr int sample_count = session_samples / 8;
constexpr double max_offset_seconds = 0.1;
constexpr char application_id[] = "gangnam_b2_session1_8_sensors_10_poses";
constexpr char timeline[] = "frame_index";
constexpr char label_sensor[] = "lidar0";
constexpr float camera_axis_length = 0.25f;
constexpr float lidar_axis_length = 0.15f;
constexpr int projection_radius_px = 12;
constexpr double infinity = std::numeric_limits<double>::infinity();
const std::vector<rerun::Color> axis_colors{{255, 0, 0}, {0, 255, 0}, {0, 0, 255}};

struct Pose {
    Eigen::Matrix3d world_from_sensor;
    Vec3 position;
};

struct Intrinsics {
    int width, height;
    double fx, fy, cx, cy, k1, k2, p1, p2;
};

struct Cloud {
    std::vector<Vec3> world;
    std::vector<rerun::Color> colors;
    std::vector<double> scores;
};

struct Observation {
    std::size_t point_index;
    double u, v, depth;
    cv::Point pixel;
    cv::Vec3b bgr;
};

// ============================================================================
// Function: trim
//
// Description:
// 문자열 양끝의 공백, 탭, 캐리지 리턴을 제거한다.
//
// Input:
// - const std::string& value: Text to trim.
//
// Output:
// - std::string: Trimmed text; empty if no other characters remain.
// ============================================================================

// Code
std::string trim(const std::string& value) {
    const auto first = value.find_first_not_of(" \t\r");
    if (first == std::string::npos) {
        return {};
    }
    return value.substr(first, value.find_last_not_of(" \t\r") - first + 1);
}

// Keywords:
// Korean: 문자열, 공백 제거, 트리밍, CSV
// English: String, Whitespace Trimming, CSV
// ============================================================================

// ============================================================================
// Function: csv_fields
//
// Description:
// CSV 행을 따옴표와 이스케이프된 따옴표를 고려해 필드로 분리한다.
//
// Input:
// - const std::string& line: A single CSV line.
//
// Output:
// - std::vector<std::string>: Trimmed fields; throws std::runtime_error for an unclosed quote.
// ============================================================================

// Code
std::vector<std::string> csv_fields(const std::string& line) {
    std::vector<std::string> fields;
    std::string field;
    bool quoted = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        const char ch = line[i];
        if (ch == '"' && quoted && i + 1 < line.size() && line[i + 1] == '"') {
            field += ch;
            ++i;
        } else if (ch == '"' && (quoted || trim(field).empty())) {
            quoted = !quoted;
        } else if (ch == ',' && !quoted) {
            fields.push_back(trim(field));
            field.clear();
        } else {
            field += ch;
        }
    }
    if (quoted) {
        throw std::runtime_error("Unclosed CSV quote");
    }
    fields.push_back(trim(field));
    return fields;
}

// Keywords:
// Korean: CSV 파싱, 필드 분리, 따옴표 이스케이프
// English: CSV Parsing, Field Splitting, Quoted Fields, Escaped Quotes
// ============================================================================

// ============================================================================
// Function: read_csv
//
// Description:
// 주석과 빈 줄을 제외한 CSV 행을 읽어 콜백에 전달한다.
//
// Input:
// - const fs::path& path: Input CSV file path.
// - ReadRow read_row: Callable receiving a std::vector<std::string> for each parsed row.
//
// Output:
// - void (no return value): Opens and reads the file and calls read_row; throws with path and line context on row errors.
// - Depends on trim and csv_fields; callback side effects and exceptions are preserved.
// ============================================================================

// Code
template <typename ReadRow>
void read_csv(const fs::path& path, ReadRow read_row) {
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("Cannot open " + path.string());
    }
    std::string line;
    for (int line_number = 1; std::getline(input, line); ++line_number) {
        line = trim(line);
        if (line.empty() || line.front() == '#') {
            continue;
        }
        try {
            read_row(csv_fields(line));
        } catch (const std::exception& error) {
            throw std::runtime_error(path.string() + ":" + std::to_string(line_number) +
                                     ": " + error.what());
        }
    }
}

// Keywords:
// Korean: CSV 읽기, 템플릿, 콜백, 파일 입출력, 오류 위치
// English: CSV Reader, Template, Callback, File I/O, Error Context, std::filesystem
// ============================================================================

// ============================================================================
// Function: load_poses
//
// Description:
// Kapture 궤적에서 센서의 월드 좌표계 포즈를 읽는다.
//
// Input:
// - const fs::path& path: Kapture trajectories CSV path; timestamps are in microseconds.
//
// Output:
// - SensorTable<Pose>: Poses indexed by timestamp and sensor ID; rotation maps sensor to world and position is in world coordinates.
// - Reads a file through read_csv; rejects invalid quaternions, malformed rows, and duplicate timestamp/sensor pairs.
// ============================================================================

// Code
SensorTable<Pose> load_poses(const fs::path& path) {
    SensorTable<Pose> poses;
    read_csv(path, [&](const auto& row) {
        if (row.size() != 9) {
            throw std::runtime_error("Expected nine trajectory fields");
        }
        Eigen::Quaterniond rotation(std::stod(row[2]), std::stod(row[3]),
                                    std::stod(row[4]), std::stod(row[5]));
        if (!rotation.coeffs().allFinite() || rotation.squaredNorm() == 0) {
            throw std::runtime_error("Invalid rotation quaternion");
        }
        // Kapture stores world-to-sensor transforms, with quaternion order WXYZ.
        const Eigen::Matrix3d inverse = rotation.normalized().conjugate().toRotationMatrix();
        const Vec3 translation(std::stod(row[6]), std::stod(row[7]), std::stod(row[8]));
        if (!poses[std::stoll(row[0])].emplace(row[1], Pose{inverse, -inverse * translation}).second) {
            throw std::runtime_error("Duplicate pose for " + row[1]);
        }
    });
    return poses;
}

// Keywords:
// Korean: Kapture, 궤적, 포즈, 쿼터니언, 역변환, 월드 좌표계
// English: Kapture, Trajectory, Pose, Quaternion WXYZ, Inverse Transform, World Coordinates, Eigen, CSV
// ============================================================================

// ============================================================================
// Function: load_records
//
// Description:
// Kapture 센서 레코드의 타임스탬프와 파일 경로를 읽는다.
//
// Input:
// - const fs::path& path: Camera or LiDAR records CSV path; timestamps are in microseconds.
//
// Output:
// - SensorTable<fs::path>: Paths indexed by timestamp and sensor ID, resolved under the sibling records_data directory.
// - Reads a file through read_csv; duplicate timestamp/sensor entries overwrite earlier entries.
// ============================================================================

// Code
SensorTable<fs::path> load_records(const fs::path& path) {
    SensorTable<fs::path> records;
    read_csv(path, [&](const auto& row) {
        if (row.size() != 3) {
            throw std::runtime_error("Expected three record fields");
        }
        records[std::stoll(row[0])][row[1]] = path.parent_path() / "records_data" / row[2];
    });
    return records;
}

// Keywords:
// Korean: Kapture, 센서 레코드, 타임스탬프, 파일 경로, CSV
// English: Kapture, Sensor Records, Timestamp, File Path, records_data, CSV
// ============================================================================

// ============================================================================
// Function: load_intrinsics
//
// Description:
// Kapture 센서 파일에서 OpenCV 카메라 내부 파라미터를 읽는다.
//
// Input:
// - const fs::path& path: Kapture sensors CSV path.
//
// Output:
// - std::map<std::string, Intrinsics>: OPENCV camera intrinsics keyed by sensor ID; dimensions and focal lengths/principal point are in pixels.
// - Reads a file through read_csv; ignores non-OPENCV cameras and other sensors.
// ============================================================================

// Code
std::map<std::string, Intrinsics> load_intrinsics(const fs::path& path) {
    std::map<std::string, Intrinsics> intrinsics;
    read_csv(path, [&](const auto& row) {
        if (row.at(2) != "camera" || row.at(3) != "OPENCV") {
            return;
        }
        intrinsics[row[0]] = {
            std::stoi(row.at(4)), std::stoi(row.at(5)),
            std::stod(row.at(6)), std::stod(row.at(7)),
            std::stod(row.at(8)), std::stod(row.at(9)),
            std::stod(row.at(10)), std::stod(row.at(11)),
            std::stod(row.at(12)), std::stod(row.at(13)),
        };
    });
    return intrinsics;
}

// Keywords:
// Korean: 카메라 내부 파라미터, 보정, 렌즈 왜곡, Kapture
// English: Camera Intrinsics, Calibration, OpenCV, Lens Distortion, Pinhole, Kapture, CSV
// ============================================================================

// ============================================================================
// Function: load_cloud
//
// Description:
// 바이너리 PCD 점군을 읽어 센서 좌표계에서 월드 좌표계로 변환한다.
//
// Input:
// - const fs::path& path: Binary PCD file path.
// - const Pose& pose: Sensor-to-world rotation and world-space sensor position.
//
// Output:
// - Cloud: World-space points, initially gray colors, and infinite color-selection scores.
// - Reads the file and throws on unsupported headers, invalid payload size, or incomplete payload; supports little-endian float32 XYZ on Linux x86-64.
// ============================================================================

// Code
Cloud load_cloud(const fs::path& path, const Pose& pose) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw std::runtime_error("Cannot open " + path.string());
    }
    std::map<std::string, std::string> header;
    std::string line;
    while (std::getline(input, line)) {
        std::istringstream fields(line);
        std::string key, value, token;
        if (!(fields >> key) || key.front() == '#') {
            continue;
        }
        while (fields >> token) {
            if (!value.empty()) {
                value += ' ';
            }
            value += token;
        }
        header[key] = value;
        if (key == "DATA") {
            break;
        }
    }
    if (header["FIELDS"] != "x y z" || header["SIZE"] != "4 4 4" ||
        header["TYPE"] != "F F F" || (header.count("COUNT") && header["COUNT"] != "1 1 1") ||
        header["DATA"] != "binary" || !header.count("POINTS")) {
        throw std::runtime_error("Unsupported PCD header: " + path.string());
    }
    // The supported Linux x86-64 target and the dataset both use little-endian float32.
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
    const auto count = std::stoll(header.at("POINTS"));
    const auto payload = input.tellg();
    input.seekg(0, std::ios::end);
    if (count < 0 || payload < 0 || count > (input.tellg() - payload) / 12) {
        throw std::runtime_error("Unexpected PCD data size: " + path.string());
    }
    input.seekg(payload);
    Cloud cloud;
    cloud.world.reserve(count);
    for (std::int64_t i = 0; i < count; ++i) {
        std::array<float, 3> xyz;
        if (!input.read(reinterpret_cast<char*>(xyz.data()), 12)) {
            throw std::runtime_error("Incomplete PCD payload: " + path.string());
        }
        cloud.world.push_back(pose.world_from_sensor * Vec3(xyz[0], xyz[1], xyz[2]) + pose.position);
    }
    cloud.colors.assign(count, rerun::Color(128, 128, 128));
    cloud.scores.assign(count, infinity);
    return cloud;
}

// Keywords:
// Korean: PCD, 바이너리 점군, 라이다, 좌표 변환, 월드 좌표계
// English: PCD, Binary Point Cloud, LiDAR, XYZ Float32, Sensor to World, Rigid Transform, Eigen
// ============================================================================

// ============================================================================
// Function: rr_vec
//
// Description:
// Eigen 3차원 벡터를 Rerun의 단정밀도 벡터로 변환한다.
//
// Input:
// - const Vec3& point: Double-precision 3D vector in the caller's coordinate system.
//
// Output:
// - rerun::encodings::Vec3D: Vector with components converted to float, in the same coordinate system.
// ============================================================================

// Code
rerun::encodings::Vec3D rr_vec(const Vec3& point) {
    return {float(point.x()), float(point.y()), float(point.z())};
}

// Keywords:
// Korean: 벡터 변환, 3차원 좌표, 단정밀도, Eigen, Rerun
// English: Vector Conversion, 3D Coordinates, Float32, Eigen, Rerun, Vec3D
// ============================================================================

// ============================================================================
// Function: rr_positions
//
// Description:
// 월드 좌표 점군을 Rerun 3차원 위치 목록으로 변환한다.
//
// Input:
// - const Cloud& cloud: Point cloud whose world field contains world-space positions.
//
// Output:
// - std::vector<rerun::Position3D>: Float-precision world-space positions in the original point order; uses rr_vec.
// ============================================================================

// Code
std::vector<rerun::Position3D> rr_positions(const Cloud& cloud) {
    std::vector<rerun::Position3D> positions;
    positions.reserve(cloud.world.size());
    for (const auto& point : cloud.world) {
        positions.emplace_back(rr_vec(point));
    }
    return positions;
}

// Keywords:
// Korean: 점군 변환, 월드 좌표계, 3차원 위치, Rerun
// English: Point Cloud Conversion, World Coordinates, Position3D, Rerun, Eigen
// ============================================================================

// ============================================================================
// Function: log_trajectory
//
// Description:
// 센서 궤적과 원점을 기록하고 카메라 좌표축을 표시한다.
//
// Input:
// - const rerun::RecordingStream& rec: Recording stream receiving static visualization entities.
// - const std::string& entity: Base Rerun entity path.
// - const std::string& sensor: Sensor ID used to select poses.
// - const SensorTable<Pose>& poses: Timestamp- and sensor-indexed world-space poses.
// - const std::vector<Timestamp>& times: Timestamps to render in order, in microseconds.
// - bool camera: Whether to render camera axes and use camera origin styling.
//
// Output:
// - void (no return value): Logs a static trajectory, origins and optional camera axes; prints the pose count to stdout.
// - Uses rr_vec, camera_axis_length and axis_colors; missing timestamps or sensors throw std::out_of_range.
// ============================================================================

// Code
void log_trajectory(const rerun::RecordingStream& rec, const std::string& entity,
                    const std::string& sensor, const SensorTable<Pose>& poses,
                    const std::vector<Timestamp>& times, bool camera) {
    std::vector<rerun::encodings::Vec3D> positions;
    std::vector<rerun::Position3D> origins, arrow_origins;
    std::vector<rerun::Vector3D> arrows;
    std::vector<rerun::Color> colors;
    for (auto time : times) {
        const auto& pose = poses.at(time).at(sensor);
        positions.push_back(rr_vec(pose.position));
        origins.emplace_back(positions.back());
        if (camera) {
            for (int axis = 0; axis < 3; ++axis) {
                arrow_origins.push_back(origins.back());
                arrows.emplace_back(rr_vec(pose.world_from_sensor.col(axis) * camera_axis_length));
                colors.push_back(axis_colors[axis]);
            }
        }
    }
    const rerun::Color white(255, 255, 255);
    rec.log_static(entity + "/trajectory",
                   rerun::LineStrips3D({rerun::components::LineStrip3D(positions)})
                       .with_colors({white}).with_radii({0.0035f}));
    rec.log_static(entity + "/origins",
                   rerun::Points3D(origins)
                       .with_colors({camera ? rerun::Color(255, 105, 180) : white})
                       .with_radii({0.025f}));
    if (camera) {
        rec.log_static(entity + "/axes", rerun::Arrows3D::from_vectors(arrows).with_origins(arrow_origins)
                       .with_colors(colors).with_radii({0.012f}));
    }
    std::cout << entity << ": " << positions.size() << " poses\n";
}

// Keywords:
// Korean: 센서 궤적, 카메라 포즈, 좌표축, 3차원 시각화
// English: Sensor Trajectory, Camera Pose, Coordinate Axes, LineStrips3D, Arrows3D, Rerun
// ============================================================================

// ============================================================================
// Function: log_camera
//
// Description:
// 라이다 점을 카메라 영상에 투영하고 가시 점의 색상을 갱신한다.
//
// Input:
// - const rerun::RecordingStream& rec: Recording stream receiving camera transform, image and projected points.
// - const std::string& sensor: Camera sensor ID and entity path component.
// - const Pose& pose: Camera-to-world rotation and world-space camera position.
// - const Intrinsics& k: OpenCV camera calibration; image dimensions and projection coordinates are in pixels.
// - const fs::path& image_path: Source image file path.
// - std::map<std::string, Cloud>& clouds: LiDAR clouds in world coordinates; colors and scores may be modified.
//
// Output:
// - void (no return value): Reads an image, logs transform and image projections, and updates cloud colors/scores for nearest-depth samples with a better image-center score.
// - Uses rr_vec, projection_radius_px and infinity; image decoding or PNG encoding failures throw.
// ============================================================================

// Code
void log_camera(const rerun::RecordingStream& rec, const std::string& sensor, const Pose& pose,
                const Intrinsics& k, const fs::path& image_path, std::map<std::string, Cloud>& clouds) {
    const std::string camera_path = "world/camera_views/" + sensor;
    const rerun::encodings::Vec3D columns[] = {
        rr_vec(pose.world_from_sensor.col(0)), rr_vec(pose.world_from_sensor.col(1)),
        rr_vec(pose.world_from_sensor.col(2)),
    };
    rec.log(camera_path, rerun::Transform3D::from_translation_mat3x3(rr_vec(pose.position), columns));
    const auto image = cv::imread(image_path.string(), cv::IMREAD_COLOR | cv::IMREAD_IGNORE_ORIENTATION);
    if (image.empty()) {
        throw std::runtime_error("Cannot decode " + image_path.string());
    }
    rec.log("camera_originals/" + sensor, rerun::EncodedImage::from_file(image_path).value_or_throw());

    cv::Mat projection = cv::Mat::zeros(image.size(), CV_8UC3);
    cv::Mat1d depth_buffer(image.rows, image.cols, infinity);
    std::map<std::string, std::vector<Observation>> observations;
    for (const auto& [lidar, cloud] : clouds) {
        std::vector<rerun::Position2D> points;
        std::vector<rerun::Color> colors;
        auto& visible_points = observations[lidar];
        for (std::size_t i = 0; i < cloud.world.size(); ++i) {
            const Vec3 p = pose.world_from_sensor.transpose() * (cloud.world[i] - pose.position);
            if (!p.allFinite() || p.z() <= 0) {
                continue;
            }
            const double x = p.x() / p.z(), y = p.y() / p.z();
            const double r2 = x * x + y * y;
            const double radial = 1 + k.k1 * r2 + k.k2 * r2 * r2;
            const double u = k.fx * (x * radial + 2 * k.p1 * x * y + k.p2 * (r2 + 2 * x * x)) + k.cx;
            const double v = k.fy * (y * radial + k.p1 * (r2 + 2 * y * y) + 2 * k.p2 * x * y) + k.cy;
            if (!(u >= 0 && u < k.width && v >= 0 && v < k.height)) {
                continue;
            }
            const cv::Point pixel(std::clamp(int(std::nearbyint(u)), 0, image.cols - 1),
                                  std::clamp(int(std::nearbyint(v)), 0, image.rows - 1));
            const auto bgr = image.at<cv::Vec3b>(pixel);
            points.emplace_back(float(u), float(v));
            colors.emplace_back(bgr[2], bgr[1], bgr[0]);
            cv::circle(projection, pixel, projection_radius_px, cv::Scalar(bgr[0], bgr[1], bgr[2]), cv::FILLED);
            auto& depth = depth_buffer(pixel.y, pixel.x);
            depth = std::min(depth, p.z());
            visible_points.push_back({i, u, v, p.z(), pixel, bgr});
        }
        rec.log("camera_projections/" + sensor + "/" + lidar,
                rerun::Points2D(points).with_colors(colors).with_radii({rerun::Radius::ui_points(2.0f)}));
    }

    // Only the nearest point across both LiDARs can contribute a color at each pixel.
    for (const auto& [lidar, samples] : observations) {
        auto& cloud = clouds.at(lidar);
        for (const auto& sample : samples) {
            const double x = (sample.u - k.cx) / image.cols;
            const double y = (sample.v - k.cy) / image.rows;
            const double score = x * x + y * y;
            if (sample.depth == depth_buffer(sample.pixel.y, sample.pixel.x) &&
                score < cloud.scores[sample.point_index]) {
                cloud.scores[sample.point_index] = score;
                cloud.colors[sample.point_index] = rerun::Color(sample.bgr[2], sample.bgr[1], sample.bgr[0]);
            }
        }
    }
    std::vector<unsigned char> png;
    if (!cv::imencode(".png", projection, png)) {
        throw std::runtime_error("Cannot encode projection for " + sensor);
    }
    rec.log(camera_path + "/image", rerun::EncodedImage::from_bytes(std::move(png), "image/png"));
}

// Keywords:
// Korean: 라이다 카메라 투영, 렌즈 왜곡, 깊이 버퍼, 점군 색상화, 가시성
// English: LiDAR Camera Projection, OpenCV Distortion, Depth Buffer, Z-buffer, Point Cloud Colorization, Rerun, PNG
// ============================================================================

// ============================================================================
// Function: select_times
//
// Description:
// 설정된 시작 인덱스부터 연속된 포즈 타임스탬프를 선택한다.
//
// Input:
// - const SensorTable<Pose>& poses: Poses ordered by timestamp in microseconds.
//
// Output:
// - std::vector<Timestamp>: sample_count timestamps starting at start_index; throws if too few entries exist.
// - Uses session_samples, start_index and sample_count compile-time constants.
// ============================================================================

// Code
std::vector<Timestamp> select_times(const SensorTable<Pose>& poses) {
    static_assert(start_index >= 0 && sample_count > 0 && start_index + sample_count <= session_samples);
    if (poses.size() < start_index + sample_count) {
        throw std::runtime_error("Not enough samples");
    }
    auto entry = std::next(poses.begin(), start_index);
    std::vector<Timestamp> times;
    for (int i = 0; i < sample_count; ++i, ++entry) {
        times.push_back(entry->first);
    }
    return times;
}

// Keywords:
// Korean: 타임스탬프 선택, 프레임 샘플링, 궤적, 시간순 정렬
// English: Timestamp Selection, Frame Sampling, Trajectory, Chronological Order, std::map
// ============================================================================

// ============================================================================
// Function: visualize
//
// Description:
// 데이터셋을 읽어 센서 궤적과 영상 및 점군을 Rerun에 기록한다.
//
// Input:
// - const fs::path& dataset: Root directory containing the Gangnam B2 camera and LiDAR dataset trees.
// - const fs::path& output: RRD output path; an empty path spawns a Rerun Viewer.
//
// Output:
// - void (no return value): Reads dataset files and blueprint, logs and flushes visualizations, saves an RRD or spawns a viewer, and prints summary statistics.
// - Requires KAPTURE_BLUEPRINT, the constants and helper functions in this file, six cameras and two LiDARs; errors propagate to the caller.
// ============================================================================

// Code
void visualize(const fs::path& dataset, const fs::path& output) {
    const auto camera_dir = dataset / "Mapping_GangnamStation_B2/B2/release/mapping/sensors";
    const auto lidar_dir = dataset / "LiDAR_GangnamStation_B2/B2/release/mapping_lidar_only/sensors";
    const auto cameras = load_poses(camera_dir / "trajectories.txt");
    const auto lidars = load_poses(lidar_dir / "trajectories.txt");
    const auto camera_times = select_times(cameras);
    const auto lidar_times = select_times(lidars);
    const auto camera_records = load_records(camera_dir / "records_camera.txt");
    const auto lidar_records = load_records(lidar_dir / "records_lidar.txt");
    const auto intrinsics = load_intrinsics(camera_dir / "sensors.txt");

    double max_offset = 0;
    for (std::size_t i = 0; i < camera_times.size(); ++i) {
        const double offset = std::abs(double(camera_times[i]) - double(lidar_times[i])) / 1e6;
        max_offset = std::max(max_offset, offset);
    }
    if (max_offset > max_offset_seconds) {
        throw std::runtime_error("Timestamp mismatch: " + std::to_string(max_offset) + " s");
    }
    const auto& camera_sensors = cameras.at(camera_times.front());
    const auto& lidar_sensors = lidars.at(lidar_times.front());
    if (camera_sensors.size() != 6 || lidar_sensors.size() != 2) {
        throw std::runtime_error("Expected 6 cameras and 2 LiDARs");
    }

    const rerun::RecordingStream rec(application_id);
    if (output.empty()) {
        rec.spawn().throw_on_failure();
    } else {
        rec.save(output.string()).throw_on_failure();
    }
    rec.try_log_file_from_path(KAPTURE_BLUEPRINT).throw_on_failure();

    for (const auto& [sensor, pose] : camera_sensors) {
        const auto& k = intrinsics.at(sensor);
        // Rerun matrices are passed as columns. Keep the calibrated principal point.
        const float projection[] = {
            float(k.fx), 0, 0, 0, float(k.fy), 0, float(k.cx), float(k.cy), 1,
        };
        rec.log_static("world/camera_views/" + sensor,
                       rerun::Pinhole(rerun::components::PinholeProjection::from_mat3x3(projection))
                           .with_resolution({float(k.width), float(k.height)})
                           .with_camera_xyz(rerun::components::ViewCoordinates::RDF)
                           .with_image_plane_distance(0.5f));
        log_trajectory(rec, "world/cameras/" + sensor, sensor, cameras, camera_times, true);
    }
    for (const auto& [sensor, pose] : lidar_sensors) {
        log_trajectory(rec, "world/lidars/" + sensor, sensor, lidars, lidar_times, false);
    }

    for (int frame = 0; frame < sample_count; ++frame) {
        const int index = start_index + frame;
        rec.set_time_sequence(timeline, index);
        const auto lidar_time = lidar_times[frame];
        const auto camera_time = camera_times[frame];
        std::map<std::string, Cloud> clouds;
        for (const auto& [sensor, first_pose] : lidar_sensors) {
            const auto& pose = lidars.at(lidar_time).at(sensor);
            const std::string entity = "world/lidars/" + sensor;
            std::vector<rerun::Vector3D> axes;
            for (int axis = 0; axis < 3; ++axis) {
                axes.emplace_back(rr_vec(pose.world_from_sensor.col(axis) * lidar_axis_length));
            }
            const auto origin = rr_vec(pose.position);
            const rerun::Color color = sensor == "lidar0" ? rerun::Color(0, 200, 255) : rerun::Color(255, 80, 200);
            rec.log(entity + "/axes", rerun::Arrows3D::from_vectors(axes)
                        .with_origins({origin, origin, origin}).with_colors({color})
                        .with_radii({0.006f}).with_labels({"X", "Y", "Z"}).with_show_labels(true));
            auto& cloud = clouds[sensor] = load_cloud(lidar_records.at(lidar_time).at(sensor), pose);
            rec.log(entity + "/point_cloud", rerun::Points3D(rr_positions(cloud)));
        }
        for (const auto& [sensor, first_pose] : camera_sensors) {
            log_camera(rec, sensor, cameras.at(camera_time).at(sensor), intrinsics.at(sensor),
                       camera_records.at(camera_time).at(sensor), clouds);
        }
        std::ostringstream scan;
        scan << "scan_" << std::setw(4) << std::setfill('0') << index;
        for (const auto& [sensor, cloud] : clouds) {
            rec.log("world/accumulated_map/" + sensor + "/" + scan.str(),
                    rerun::Points3D(rr_positions(cloud)).with_colors(cloud.colors));
        }
        const Vec3 label_pos = lidars.at(lidar_time).at(label_sensor).position + Vec3(0, 0, 0.25);
        const std::string label = "Frame " + std::to_string(frame + 1) + " / " + std::to_string(sample_count) +
                                  " | Dataset Index: " + std::to_string(index);
        rec.log(std::string("world/lidars/") + label_sensor + "/frame_label",
                rerun::Points3D({rr_vec(label_pos)}).with_radii({0.0f})
                    .with_labels({label}).with_show_labels(true));
    }
    rec.flush_blocking().throw_on_failure();
    std::cout << "Selected indices: " << start_index << ".." << start_index + sample_count - 1 << '\n'
              << "Total poses: " << (camera_sensors.size() + lidar_sensors.size()) * sample_count << '\n'
              << "Maximum time offset: " << std::fixed << std::setprecision(1) << max_offset * 1000 << " ms\n";
}

// Keywords:
// Korean: Kapture 시각화, 카메라 라이다 동기화, 궤적, 점군 색상화, 누적 지도
// English: Kapture Visualization, Camera LiDAR Synchronization, Trajectory, Point Cloud Colorization, Accumulated Map, Rerun, RRD, Blueprint
// ============================================================================
}  // namespace

// ============================================================================
// Function: main
//
// Description:
// 명령행 인수를 해석하고 데이터셋 시각화를 실행한다.
//
// Input:
// - int argc: Number of command-line arguments, including the program name.
// - char** argv: Argument array; optional entries are dataset root and output RRD path, or --help.
//
// Output:
// - int: 0 on successful execution or help, 1 for excessive arguments or a caught error.
// - Prints usage or errors; calls visualize, which reads files and launches a viewer or writes an RRD. KAPTURE_DATASET supplies the default dataset root.
// ============================================================================

// Code
int main(int argc, char** argv) {
    if (argc > 3 || (argc > 1 && std::string(argv[1]) == "--help")) {
        std::cout << "Usage: visualize_kapture_poses [dataset_dir] [output.rrd]\n";
        return argc > 3 ? 1 : 0;
    }
    try {
        visualize(argc > 1 ? fs::path(argv[1]) : fs::path(KAPTURE_DATASET), argc > 2 ? fs::path(argv[2]) : fs::path{});
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

// Keywords:
// Korean: 명령행 인수, 프로그램 진입점, 사용법, 오류 처리
// English: Command Line, Entry Point, CLI, Usage, Exception Handling, KAPTURE_DATASET, RRD
// ============================================================================
