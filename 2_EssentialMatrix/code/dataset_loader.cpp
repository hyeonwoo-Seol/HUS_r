// Kapture 데이터셋의 카메라 보정 정보, 이미지 경로와 정답 포즈를 타임스탬프로 연결하고 요청한 프레임의 이미지를 읽습니다.

#include "dataset_loader.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>

namespace kapture {
namespace {
namespace fs = std::filesystem;
constexpr std::size_t start_index = DatasetLoader::start_frame_index;
constexpr std::size_t frame_count = 10;
// B2 데이터셋의 타임스탬프는 마이크로초 단위이며 프레임 간격은 2초입니다.
constexpr std::int64_t expected_interval = 2000000;

// CSV 필드 양끝의 공백을 제거합니다.
std::string trim(const std::string& s) {
    const auto first = s.find_first_not_of(" \t\r\n");
    return first == std::string::npos ? "" : s.substr(first, s.find_last_not_of(" \t\r\n") - first + 1);
}

// 따옴표 안의 쉼표와 이중 따옴표 이스케이프를 처리합니다.
std::vector<std::string> fields(const std::string& line) {
    std::vector<std::string> result;
    std::string field;
    bool quoted = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        const char c = line[i];
        if (c == '"' && quoted && i + 1 < line.size() && line[i + 1] == '"') {
            field += c; ++i;
        } else if (c == '"' && (quoted || trim(field).empty())) {
            quoted = !quoted;
        } else if (c == ',' && !quoted) {
            result.push_back(trim(field)); field.clear();
        } else {
            field += c;
        }
    }
    if (quoted) throw std::runtime_error("Unclosed CSV quote");
    result.push_back(trim(field));
    return result;
}

// 주석과 빈 줄을 건너뛰고 오류가 발생하면 파일명과 행 번호를 덧붙입니다.
template <typename F> void read_csv(const fs::path& path, F consume) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Cannot open " + path.string());
    std::string line;
    std::size_t number = 0;
    while (std::getline(in, line)) {
        ++number; line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        try { consume(fields(line)); }
        catch (const std::exception& e) {
            throw std::runtime_error(path.string() + ":" + std::to_string(number) + ": " + e.what());
        }
    }
    if (in.bad()) throw std::runtime_error("Error reading " + path.string());
}

double number(const std::string& value) {
    std::size_t end = 0;
    double result = std::stod(value, &end);
    if (end != value.size() || !std::isfinite(result)) throw std::runtime_error("Invalid number: " + value);
    return result;
}
std::int64_t timestamp(const std::string& value) {
    std::size_t end = 0;
    auto result = std::stoll(value, &end);
    if (end != value.size()) throw std::runtime_error("Invalid timestamp: " + value);
    return result;
}
int dimension(const std::string& value) {
    std::size_t end = 0;
    int result = std::stoi(value, &end);
    if (end != value.size() || result <= 0) throw std::runtime_error("Invalid image dimension: " + value);
    return result;
}
}  // namespace

// 센서 정의, 이미지 기록, 포즈를 카메라 ID와 타임스탬프로 연결합니다.
DatasetLoader::DatasetLoader(const fs::path& dataset_root) {
    const auto dir = dataset_root / "Mapping_GangnamStation_B2/B2/release/mapping/sensors";
    bool found = false;
    read_csv(dir / "sensors.txt", [&](const auto& row) {
        if (row.empty() || row[0] != camera_id) return;
        if (found || row.size() != 14 || row[2] != "camera" || row[3] != "OPENCV")
            throw std::runtime_error("Duplicate or invalid OPENCV camera definition");
        calibration_ = {dimension(row[4]), dimension(row[5]), number(row[6]), number(row[7]),
                        number(row[8]), number(row[9]), number(row[10]), number(row[11]),
                        number(row[12]), number(row[13])};
        if (calibration_.fx <= 0 || calibration_.fy <= 0) throw std::runtime_error("Invalid focal length");
        found = true;
    });
    if (!found) throw std::runtime_error("Camera calibration not found: " + std::string(camera_id));

    // 정수 타임스탬프를 키로 사용하여 정밀도를 보존하고 시간순으로 정렬합니다.
    std::map<std::int64_t, fs::path> images;
    read_csv(dir / "records_camera.txt", [&](const auto& row) {
        if (row.size() != 3) throw std::runtime_error("Expected three camera record fields");
        if (row[1] != camera_id) return;
        fs::path relative(row[2]);
        if (relative.empty() || relative.is_absolute()) throw std::runtime_error("Invalid image path");
        for (const auto& part : relative) if (part == "..") throw std::runtime_error("Invalid image path");
        if (!images.emplace(timestamp(row[0]), relative).second) throw std::runtime_error("Duplicate camera timestamp");
    });
    if (images.size() < start_index + frame_count) throw std::runtime_error("Fewer than 30 camera records");
    // 선택 구간까지 같은 세션과 일정한 프레임 간격이 유지되는지 확인합니다.
    const auto session = images.begin()->second.begin()->string();
    std::int64_t previous_timestamp = 0;
    std::size_t index = 0;
    for (auto it = images.begin(); it != images.end() && records_.size() < frame_count; ++it, ++index) {
        if (it->second.begin()->string() != session) throw std::runtime_error("Frames cross recording sessions");
        if (index > 0 && it->first - previous_timestamp != expected_interval)
            throw std::runtime_error("Unexpected interval between camera frames");
        previous_timestamp = it->first;
        if (index < start_index) continue;
        const auto path = dir / "records_data" / it->second;
        if (!fs::is_regular_file(path)) throw std::runtime_error("Image not found: " + path.string());
        records_.push_back({it->first, path, {}});
    }
    // 선택한 프레임에 해당하는 월드 → 카메라 포즈만 읽습니다.
    std::map<std::int64_t, Pose> poses;
    read_csv(dir / "trajectories.txt", [&](const auto& row) {
        if (row.size() != 9) throw std::runtime_error("Expected nine trajectory fields");
        if (row[1] != camera_id) return;
        const auto time = timestamp(row[0]);
        if (time < records_.front().timestamp || time > records_.back().timestamp) return;
        Eigen::Quaterniond q(number(row[2]), number(row[3]), number(row[4]), number(row[5]));
        if (std::abs(q.norm() - 1.0) > 1e-5) throw std::runtime_error("Quaternion is not normalized");
        Eigen::Matrix3d rotation = q.normalized().toRotationMatrix();
        if (!(rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-9) ||
            std::abs(rotation.determinant() - 1.0) > 1e-9) throw std::runtime_error("Invalid rotation matrix");
        Pose pose{rotation, Eigen::Vector3d(number(row[6]), number(row[7]), number(row[8]))};
        if (!poses.emplace(time, pose).second) throw std::runtime_error("Duplicate pose timestamp");
    });
    for (auto& record : records_) {
        auto it = poses.find(record.timestamp);
        if (it == poses.end()) throw std::runtime_error("Missing pose for timestamp " + std::to_string(record.timestamp));
        record.pose = it->second;
    }
}

// 이미지를 필요할 때 디코딩하고 보정 정보의 해상도와 비교합니다.
Frame DatasetLoader::load_frame(std::size_t index) const {
    const auto& record = records_.at(index);
    auto image = cv::imread(record.path.string(), cv::IMREAD_COLOR);
    if (image.empty()) throw std::runtime_error("Cannot decode image: " + record.path.string());
    if (image.cols != calibration_.width || image.rows != calibration_.height)
        throw std::runtime_error("Image dimensions disagree with calibration: " + record.path.string());
    return {record.timestamp, record.path, calibration_, record.pose, std::move(image)};
}

cv::Mat Frame::grayscale() const {
    cv::Mat gray;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    return gray;
}
}  // namespace kapture
