// Reference dependencies and reuse notes:
// - 이 파일은 code/의 C++ 소스·헤더 및 Python 스크립트를 모은 참조 문서이다.
// - 서로 다른 번역 단위, main 함수와 Python 코드가 포함되어 있으므로 단일 실행 파일이 아니다.
//   원본 코드 보존을 위해 각 파일은 비활성화했으며 빌드는 기존 CMakeLists.txt를 사용한다.
// - C++17, Eigen3, Rerun C++ SDK, OpenCV core/imgcodecs/imgproc/features/geometry/dnn이 필요하다.
// - 학습 기반 방법은 models 디렉터리의 ONNX 모델과 해당 OpenCV API가 필요하다.
// - DatasetLoader 설정은 카메라 40029628_02, 시작 인덱스 120, 10프레임이다.
//   Kapture 포즈는 월드→카메라 변환, 타임스탬프는 마이크로초이다.
// - Python 스크립트는 별도 실행용이며 경로와 인덱스는 원본 그대로이다.
// - 선언, 타입, 상수, 오류 처리와 기존 주석도 출처별로 보존한다.

// ============================================================================
// Source: code/dataset_loader.cpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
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
// ============================================================================
// Function: trim
//
// Description:
// 문자열 양끝의 공백을 제거한다.
//
// Input:
// - s: CSV 필드 문자열.
//
// Output:
// - 공백을 제거한 문자열.
// ============================================================================

// Code
std::string trim(const std::string& s) {
    const auto first = s.find_first_not_of(" \t\r\n");
    return first == std::string::npos ? "" : s.substr(first, s.find_last_not_of(" \t\r\n") - first + 1);
}

// Keywords:
// Korean: 문자열, 공백 제거
// English: String, Trimming
// ============================================================================


// 따옴표 안의 쉼표와 이중 따옴표 이스케이프를 처리합니다.
// ============================================================================
// Function: fields
//
// Description:
// CSV 행을 따옴표와 이스케이프를 고려해 분리한다.
//
// Input:
// - line: CSV 한 행.
//
// Output:
// - 필드 목록; 따옴표가 닫히지 않으면 예외.
// ============================================================================

// Code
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

// Keywords:
// Korean: CSV 파싱, 따옴표
// English: CSV Parsing, Quoted Fields
// ============================================================================


// 주석과 빈 줄을 건너뛰고 오류가 발생하면 파일명과 행 번호를 덧붙입니다.
// ============================================================================
// Function: read_csv
//
// Description:
// 빈 줄과 주석을 제외한 CSV 행을 콜백에 전달한다.
//
// Input:
// - path: CSV 경로; consume: 행 처리 콜백.
//
// Output:
// - 반환값 없음; 읽기 또는 행 처리 오류에 경로와 행 번호를 제공한다.
// ============================================================================

// Code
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

// Keywords:
// Korean: CSV 읽기, 콜백, 오류 처리
// English: CSV Reader, Callback, Error Context
// ============================================================================


// ============================================================================
// Function: number
//
// Description:
// 유한한 실수를 엄격하게 파싱한다.
//
// Input:
// - value: 실수 문자열.
//
// Output:
// - double; 형식이 잘못되거나 유한하지 않으면 예외.
// ============================================================================

// Code
double number(const std::string& value) {
    std::size_t end = 0;
    double result = std::stod(value, &end);
    if (end != value.size() || !std::isfinite(result)) throw std::runtime_error("Invalid number: " + value);
    return result;
}

// Keywords:
// Korean: 숫자 검증, 실수
// English: Number Parsing, Finite Validation
// ============================================================================

// ============================================================================
// Function: timestamp
//
// Description:
// 정수 타임스탬프를 파싱한다.
//
// Input:
// - value: 타임스탬프 문자열.
//
// Output:
// - int64 타임스탬프; 잘못된 값은 예외.
// ============================================================================

// Code
std::int64_t timestamp(const std::string& value) {
    std::size_t end = 0;
    auto result = std::stoll(value, &end);
    if (end != value.size()) throw std::runtime_error("Invalid timestamp: " + value);
    return result;
}

// Keywords:
// Korean: 타임스탬프, 정수
// English: Timestamp, Integer Parsing
// ============================================================================

// ============================================================================
// Function: dimension
//
// Description:
// 양수 이미지 크기를 파싱한다.
//
// Input:
// - value: 이미지 크기 문자열.
//
// Output:
// - int 크기; 양수가 아니거나 잘못된 값은 예외.
// ============================================================================

// Code
int dimension(const std::string& value) {
    std::size_t end = 0;
    int result = std::stoi(value, &end);
    if (end != value.size() || result <= 0) throw std::runtime_error("Invalid image dimension: " + value);
    return result;
}

// Keywords:
// Korean: 이미지 크기, 검증
// English: Image Dimension, Validation
// ============================================================================

}  // namespace

// 센서 정의, 이미지 기록, 포즈를 카메라 ID와 타임스탬프로 연결합니다.
// ============================================================================
// Function: DatasetLoader::DatasetLoader
//
// Description:
// 카메라 보정, 이미지 기록과 정답 포즈를 읽어 프레임을 구성한다.
//
// Input:
// - dataset_root: Kapture 데이터셋 루트.
//
// Output:
// - 초기화된 로더; 데이터가 누락되거나 유효하지 않으면 예외.
// ============================================================================

// Code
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

// Keywords:
// Korean: Kapture, 데이터셋, 보정, 포즈
// English: Kapture, Dataset Loader, Calibration, Pose
// ============================================================================


// 이미지를 필요할 때 디코딩하고 보정 정보의 해상도와 비교합니다.
// ============================================================================
// Function: DatasetLoader::load_frame
//
// Description:
// 선택한 프레임의 이미지를 읽고 해상도를 검증한다.
//
// Input:
// - index: 선택된 프레임의 0 기반 인덱스.
//
// Output:
// - Frame: 타임스탬프, 경로, 보정, GT 포즈와 BGR 이미지.
// ============================================================================

// Code
Frame DatasetLoader::load_frame(std::size_t index) const {
    const auto& record = records_.at(index);
    auto image = cv::imread(record.path.string(), cv::IMREAD_COLOR);
    if (image.empty()) throw std::runtime_error("Cannot decode image: " + record.path.string());
    if (image.cols != calibration_.width || image.rows != calibration_.height)
        throw std::runtime_error("Image dimensions disagree with calibration: " + record.path.string());
    return {record.timestamp, record.path, calibration_, record.pose, std::move(image)};
}

// Keywords:
// Korean: 프레임, 이미지 로딩
// English: Frame, Image Loading, OpenCV
// ============================================================================


// ============================================================================
// Function: Frame::grayscale
//
// Description:
// 프레임의 BGR 이미지를 회색조로 변환한다.
//
// Input:
// - 현재 Frame의 bgr 이미지.
//
// Output:
// - cv::Mat 회색조 이미지.
// ============================================================================

// Code
cv::Mat Frame::grayscale() const {
    cv::Mat gray;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    return gray;
}

// Keywords:
// Korean: 회색조, 이미지 변환
// English: Grayscale, Image Conversion
// ============================================================================

}  // namespace kapture
#endif

// ============================================================================
// Source: code/dataset_loader.hpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// Kapture 데이터셋의 카메라 보정 정보, 포즈, 프레임 자료형과 프레임 로더를 선언합니다.

#pragma once

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include <cstdint>
#include <filesystem>
#include <vector>

namespace kapture {

// OPENCV 카메라 모델의 내부 파라미터와 렌즈 왜곡 계수입니다.
struct Calibration {
    int width, height;
    double fx, fy, cx, cy, k1, k2, p1, p2;
};

// Kapture의 변환 관계는 p_camera = R_cw * p_world + t_cw입니다.
// 월드 좌표를 카메라 좌표로 변환하는 정답 포즈입니다.
struct Pose {
    Eigen::Matrix3d R_cw;
    Eigen::Vector3d t_cw;
    Eigen::Vector3d camera_center() const { return -R_cw.transpose() * t_cw; }
};

// 한 시점의 이미지, 보정 정보와 정답 포즈를 함께 보관합니다.
struct Frame {
    std::int64_t timestamp;
    std::filesystem::path image_path;
    Calibration calibration;
    Pose ground_truth;
    cv::Mat bgr;  // OpenCV의 BGR 순서이며, 필요하면 표시 전에 RGB로 변환합니다.
    cv::Mat grayscale() const;
};

// 첫 세션의 인덱스 20~29 프레임을 선택하고 이미지는 요청할 때 읽습니다.
class DatasetLoader {
public:
    explicit DatasetLoader(const std::filesystem::path& dataset_root);
    std::size_t size() const { return records_.size(); }
    Frame load_frame(std::size_t index) const;
    // 후보: 20, 50, 118~116
    static constexpr std::size_t start_frame_index = 120;
    static constexpr const char* camera_id = "40029628_02";

private:
    struct Record { std::int64_t timestamp; std::filesystem::path path; Pose pose; };
    Calibration calibration_{};
    std::vector<Record> records_;
};
}  // namespace kapture
#endif

// ============================================================================
// Source: code/essential_estimator.cpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 렌즈 왜곡을 보정한 특징점 대응으로 본질 행렬을 추정하고 RANSAC에서 채택한 대응점을 표시하는 마스크를 반환합니다.

#include "essential_estimator.hpp"
#include <opencv2/geometry.hpp>
#include <cmath>
namespace vo {
// ============================================================================
// Function: estimate_essential
//
// Description:
// 왜곡 보정된 대응점에서 RANSAC으로 본질 행렬을 추정한다.
//
// Input:
// - first, second: 특징; matches: 대응점; c: 보정; pixels: 픽셀 임계값; confidence: 신뢰도.
//
// Output:
// - EssentialResult: 행렬, 인라이어 마스크와 실패 사유.
// ============================================================================

// Code
EssentialResult estimate_essential(const Features& first, const Features& second, const Matches& matches,
                                   const kapture::Calibration& c, double pixels, double confidence) {
    EssentialResult out;
    auto fail = [&](const std::string& message) { out.reason = message; out.matrix.release(); out.inlier_mask.release(); out.inliers = 0; return out; };
    if (!std::isfinite(c.fx) || !std::isfinite(c.fy) || c.fx <= 0 || c.fy <= 0 ||
        !std::isfinite(pixels) || pixels <= 0 || !(confidence > 0 && confidence < 1)) return fail("invalid calibration or RANSAC settings");
    // 최소 다섯 점으로 여러 해가 나오는 경우를 피하고 충분한 입력을 요구합니다.
    if (matches.correspondences.size() < 8) return fail("fewer than 8 correspondences");
    std::vector<cv::Point2d> p1, p2;
    for (const auto& m : matches.correspondences) {
        if (m.queryIdx < 0 || m.trainIdx < 0 || m.queryIdx >= static_cast<int>(first.keypoints.size()) || m.trainIdx >= static_cast<int>(second.keypoints.size())) return fail("invalid match index");
        const auto a = first.keypoints[m.queryIdx].pt, b = second.keypoints[m.trainIdx].pt;
        if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x) || !std::isfinite(b.y)) return fail("non-finite keypoint");
        p1.emplace_back(a.x,a.y); p2.emplace_back(b.x,b.y);
    }
    try {
        double kdata[] = {c.fx,0,c.cx, 0,c.fy,c.cy, 0,0,1};
        const cv::Mat K(3,3,CV_64F,kdata);
        double ddata[] = {c.k1,c.k2,c.p1,c.p2};
        const cv::Mat distortion(1,4,CV_64F,ddata);
        std::vector<cv::Point2d> n1,n2;
        // 렌즈 왜곡을 제거하고 카메라 내부 파라미터로 정규화합니다.
        cv::undistortPoints(p1,n1,K,distortion);
        cv::undistortPoints(p2,n2,K,distortion);
        for (size_t i=0;i<n1.size();++i)
            if (!std::isfinite(n1[i].x) || !std::isfinite(n1[i].y) || !std::isfinite(n2[i].x) || !std::isfinite(n2[i].y)) return fail("non-finite undistorted coordinates");
        // 픽셀 기준 1픽셀을 평균 초점거리로 나누어 정규 좌표 단위로 변환합니다.
        out.normalized_threshold = pixels / ((c.fx+c.fy)*0.5);
        // 같은 입력에서 RANSAC 결과를 재현할 수 있도록 난수 시드를 고정합니다.
        cv::setRNGSeed(42);
        out.matrix = cv::findEssentialMat(n1,n2,1.0,cv::Point2d(0,0),cv::RANSAC,confidence,out.normalized_threshold,1000,out.inlier_mask);
        if (out.matrix.rows != 3 || out.matrix.cols != 3 || !cv::checkRange(out.matrix) || cv::norm(out.matrix) < 1e-12) return fail("essential matrix estimation failed");
        if (out.inlier_mask.total() != matches.correspondences.size() || out.inlier_mask.type() != CV_8U) return fail("invalid RANSAC mask");
        out.inliers = cv::countNonZero(out.inlier_mask);
        out.measured_inliers = out.inliers;
        if (out.inliers < 5) return fail("fewer than 5 RANSAC inliers");
        out.success = true;
        return out;
    } catch (const cv::Exception& e) { return fail(e.what()); }
}

// Keywords:
// Korean: 본질 행렬, 왜곡 보정, RANSAC
// English: Essential Matrix, Undistortion, RANSAC
// ============================================================================

}
#endif

// ============================================================================
// Source: code/essential_estimator.hpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 본질 행렬 추정 함수와 행렬, RANSAC 판정 및 실패 원인을 담는 결과 자료형을 선언합니다.

#pragma once
#include "dataset_loader.hpp"
#include "feature_matching.hpp"
#include <string>
#include <optional>
namespace vo {
// 본질 행렬과 RANSAC 판정 결과, 실패 원인을 함께 반환합니다.
struct EssentialResult {
    bool success = false;
    std::string reason;
    cv::Mat matrix;
    cv::Mat inlier_mask; // matches.correspondences와 같은 순서
    int inliers = 0;
    std::optional<int> measured_inliers;
    double normalized_threshold = 0;
};
// 왜곡을 보정한 대응점으로 본질 행렬을 추정합니다. 임계값은 픽셀 단위입니다.
EssentialResult estimate_essential(const Features&, const Features&, const Matches&, const kapture::Calibration&,
                                   double pixel_threshold = 1.0, double confidence = 0.999);
}
#endif

// ============================================================================
// Source: code/export_ground_truth_20to29.py
// ============================================================================

// Python script: GT 포즈를 읽어 프레임 120~129의 궤적 CSV를 생성한다.
// Input: SIFT_BF_trajectory.csv와 Kapture trajectories.txt.
// Output: GroundTruth_trajectory.csv; 검증 실패 또는 파일 오류 시 중단한다.
// Keywords:
// Korean: 정답 궤적, 쿼터니언, CSV
// English: Ground Truth, Quaternion, Camera Center, CSV, Python

/*
import csv
import math
from pathlib import Path

root = Path(__file__).resolve().parent.parent
reference = root / 'vo_results_20to29/SIFT_BF_trajectory.csv'
source = root / '../dataset/Mapping_GangnamStation_B2/B2/release/mapping/sensors/trajectories.txt'
output = root / 'vo_results_20to29/GroundTruth_trajectory.csv'

with reference.open(newline='') as f:
    frames = list(csv.DictReader(f))
assert [int(row['frame_index']) for row in frames] == list(range(120, 130))
timestamps = {row['timestamp'] for row in frames}
assert len(timestamps) == len(frames)
poses = {}
with source.open(newline='') as f:
    for row in csv.reader(line for line in f if not line.startswith('#')):
        row = [value.strip() for value in row]
        if row[1] != '40029628_02' or row[0] not in timestamps:
            continue
        assert row[0] not in poses
        qw, qx, qy, qz, tx, ty, tz = map(float, row[2:])
        norm = math.sqrt(qw*qw + qx*qx + qy*qy + qz*qz)
        assert math.isfinite(norm) and abs(norm - 1) <= 1e-5
        assert all(math.isfinite(t) for t in (tx, ty, tz))
        w, x, y, z = (q / norm for q in (qw, qx, qy, qz))
        rotation = (
            (1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)),
            (2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)),
            (2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)),
        )
        t = (tx, ty, tz)
        center = [-sum(rotation[i][j] * t[i] for i in range(3)) for j in range(3)]
        poses[row[0]] = center + [value for r, v in zip(rotation, t) for value in (*r, v)]
assert poses.keys() == timestamps
with output.open('w', newline='') as f:
    writer = csv.writer(f)
    writer.writerow(['frame_index', 'timestamp', 'status', 'reason', 'center_x', 'center_y', 'center_z',
                     'r00', 'r01', 'r02', 'tx', 'r10', 'r11', 'r12', 'ty', 'r20', 'r21', 'r22', 'tz'])
    for i, frame in enumerate(frames):
        writer.writerow([frame['frame_index'], frame['timestamp'], 'initial' if i == 0 else 'ok', '',
                         *[format(value, '.17g') for value in poses[frame['timestamp']]]])
print(output)
*/

// ============================================================================
// Source: code/feature_matching.cpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// SIFT, ORB, ALIKED, DISK로 영상의 특징을 추출하고 BF 또는 LightGlue로 두 영상의 대응점을 찾습니다.

#include "feature_matching.hpp"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <filesystem>
#include <stdexcept>

namespace vo {
using Clock = std::chrono::steady_clock;
// ============================================================================
// Function: elapsed
//
// Description:
// 시작 시각부터 경과한 시간을 밀리초로 계산한다.
//
// Input:
// - start: steady_clock 시작 시각.
//
// Output:
// - double 경과 시간(ms).
// ============================================================================

// Code
static double elapsed(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// Keywords:
// Korean: 시간 측정
// English: Elapsed Time, Milliseconds
// ============================================================================

// 방법에 맞는 검출기를 생성하고 특징점과 디스크립터를 추출합니다.
// ============================================================================
// Function: extract_features
//
// Description:
// 검출기로 특징점과 디스크립터를 추출하고 결과를 검증한다.
//
// Input:
// - bgr: 입력 영상; method: 검출기; max_features: 제한; models: 모델 디렉터리.
//
// Output:
// - Features: 특징점, 디스크립터, 시간 및 학습 모델용 좌표; 오류 시 예외.
// ============================================================================

// Code
Features extract_features(const cv::Mat& bgr, const std::string& method, int max_features, const std::string& models) {
    if (bgr.empty() || max_features <= 0) throw std::invalid_argument("Invalid image or feature limit");
    cv::Ptr<cv::Feature2D> extractor;
    if (method == "SIFT") extractor = cv::SIFT::create(max_features);
    else if (method == "ORB") extractor = cv::ORB::create(max_features);
    else if (method == "ALIKED") extractor = cv::ALIKED::create((std::filesystem::path(models) / "aliked-n16rot-top1k-640.onnx").string());
    else if (method == "DISK") extractor = cv::DISK::create((std::filesystem::path(models) / "disk.onnx").string(), max_features, 0.f, cv::Size(640, 640));
    else throw std::invalid_argument("Unsupported feature extractor: " + method);
    cv::Mat gray;
    const bool learned = method == "ALIKED" || method == "DISK";
    double scale = 1; int left = 0, top = 0;
    // 학습 모델 입력에 맞춰 비율을 유지한 채 정사각형으로 패딩합니다.
    if (learned) {
        scale = std::min(640.0 / bgr.cols, 640.0 / bgr.rows);
        cv::Mat resized;
        cv::resize(bgr, resized, cv::Size(cvRound(bgr.cols * scale), cvRound(bgr.rows * scale)));
        left = (640 - resized.cols) / 2; top = (640 - resized.rows) / 2;
        cv::copyMakeBorder(resized, gray, top, 640 - resized.rows - top, left, 640 - resized.cols - left, cv::BORDER_CONSTANT);
    } else cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    Features result;
    const auto start = Clock::now();
    extractor->detectAndCompute(gray, cv::noArray(), result.keypoints, result.descriptors);
    result.extraction_ms = elapsed(start);
    // 패딩 영역의 점을 제거하고 이미지 원본 좌표로 되돌립니다.
    if (learned) {
        Features filtered;
        filtered.extraction_ms = result.extraction_ms;
        filtered.matcher_image_size = gray.size();
        for (int i = 0; i < static_cast<int>(result.keypoints.size()); ++i) {
            auto kp = result.keypoints[i];
            const auto net_kp = kp;
            // 크기 조정 시 정수 반올림을 고려해 각 축을 독립적으로 복원합니다.
            const int rw = cvRound(bgr.cols * scale), rh = cvRound(bgr.rows * scale);
            kp.pt.x = (kp.pt.x - left) * bgr.cols / rw;
            kp.pt.y = (kp.pt.y - top) * bgr.rows / rh;
            if (kp.pt.x < 0 || kp.pt.y < 0 || kp.pt.x >= bgr.cols || kp.pt.y >= bgr.rows) continue;
            filtered.keypoints.push_back(kp);
            filtered.matcher_keypoints.push_back(net_kp);
            filtered.descriptors.push_back(result.descriptors.row(i));
        }
        result = std::move(filtered);
    }
    if (!result.descriptors.empty() && result.descriptors.rows != static_cast<int>(result.keypoints.size()))
        throw std::runtime_error("Descriptor and keypoint counts differ");
    if (!result.descriptors.empty() && !cv::checkRange(result.descriptors))
        throw std::runtime_error("Non-finite descriptors");
    if (learned && !result.descriptors.empty() && (result.descriptors.type() != CV_32F || result.descriptors.cols != 128))
        throw std::runtime_error("Learned model must return float32 128-dimensional descriptors");
    for (const auto& kp : result.keypoints)
        if (!std::isfinite(kp.pt.x) || !std::isfinite(kp.pt.y)) throw std::runtime_error("Non-finite keypoint");
    return result;
}

// Keywords:
// Korean: 특징 추출, 패딩, 디스크립터
// English: Feature Extraction, SIFT, ORB, ALIKED, DISK
// ============================================================================

// 최근접 후보 두 개에 비율 검사를 적용하고 중복 대응을 제거합니다.
// ============================================================================
// Function: match_bf
//
// Description:
// 최근접 이웃 비율 검사와 중복 제거로 대응점을 구한다.
//
// Input:
// - first, second: 특징; method: 디스크립터 종류; ratio: 비율 임계값.
//
// Output:
// - Matches: 필터링한 대응점과 측정 시간; 잘못된 입력은 예외.
// ============================================================================

// Code
Matches match_bf(const Features& first, const Features& second, const std::string& method, float ratio) {
    if (!(ratio > 0 && ratio < 1)) throw std::invalid_argument("Ratio must be between 0 and 1");
    const int norm = method == "ORB" ? cv::NORM_HAMMING : (method == "SIFT" || method == "ALIKED" || method == "DISK") ? cv::NORM_L2 : -1;
    if (norm < 0) throw std::invalid_argument("Unsupported BF descriptor type: " + method);
    Matches result;
    if (first.descriptors.empty() || second.descriptors.rows < 2) return result;
    const int expected_type = method == "ORB" ? CV_8U : CV_32F;
    if (first.descriptors.type() != expected_type || second.descriptors.type() != expected_type ||
        first.descriptors.cols != second.descriptors.cols ||
        first.descriptors.rows != static_cast<int>(first.keypoints.size()) ||
        second.descriptors.rows != static_cast<int>(second.keypoints.size()))
        throw std::invalid_argument("Invalid descriptor type, dimensions, or keypoint count");
    const auto start = Clock::now();
    std::vector<std::vector<cv::DMatch>> nearest;
    cv::BFMatcher(norm).knnMatch(first.descriptors, second.descriptors, nearest, 2);
    std::vector<cv::DMatch> candidates;
    for (const auto& pair : nearest) {
        if (pair.empty()) continue;
        ++result.before_filtering;
        if (pair.size() < 2) continue;
        const auto& m = pair[0];
        if (m.queryIdx < 0 || m.queryIdx >= first.descriptors.rows || m.trainIdx < 0 ||
            m.trainIdx >= second.descriptors.rows || !std::isfinite(m.distance) ||
            !std::isfinite(pair[1].distance) || !(m.distance < ratio * pair[1].distance)) continue;
        candidates.push_back(m);
    }
    // 두 번째 이미지의 특징점은 한 번만 사용하며 디스크립터 거리가 작은 매칭을 우선합니다.
    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) { return a.distance < b.distance; });
    std::set<int> used_train;
    for (const auto& m : candidates) if (used_train.insert(m.trainIdx).second) result.correspondences.push_back(m);
    result.matching_ms = elapsed(start);
    return result;
}

// Keywords:
// Korean: 특징 매칭, 비율 검사
// English: Brute Force, Ratio Test, Matching
// ============================================================================


// 모델 종류에 맞는 좌표 정규화와 신뢰도 기준으로 학습 기반 매칭을 수행합니다.
// ============================================================================
// Function: match_lightglue
//
// Description:
// 학습 모델로 ALIKED 또는 DISK 특징을 매칭한다.
//
// Input:
// - first, second: 특징; method: 모델 종류; models: 모델 디렉터리.
//
// Output:
// - Matches: 대응점과 측정 시간; 잘못된 입력 또는 결과는 예외.
// ============================================================================

// Code
Matches match_lightglue(const Features& first, const Features& second, const std::string& method, const std::string& models) {
    if (method != "ALIKED" && method != "DISK") throw std::invalid_argument("Incompatible LightGlue feature type");
    auto matcher = cv::LightGlueMatcher::create((std::filesystem::path(models) / (method == "ALIKED" ? "aliked_lightglue.onnx" : "disk_lightglue.onnx")).string(), 0.2f, 0, 0, method == "ALIKED" ? cv::LG_ALIKED : cv::LG_DISK);
    Matches result;
    if (first.descriptors.empty() || second.descriptors.empty()) return result;
    matcher->setImagePairInfo(first.matcher_keypoints, second.matcher_keypoints, first.matcher_image_size, second.matcher_image_size);
    const auto start = Clock::now();
    matcher->match(first.descriptors, second.descriptors, result.correspondences);
    result.matching_ms = elapsed(start);
    result.before_filtering = result.correspondences.size(); // API에서 이미 신뢰도 필터링을 적용했습니다.
    for (const auto& m : result.correspondences)
        if (m.queryIdx < 0 || m.trainIdx < 0 || m.queryIdx >= first.descriptors.rows || m.trainIdx >= second.descriptors.rows || !std::isfinite(m.distance))
            throw std::runtime_error("Invalid LightGlue correspondence");
    return result;
}

// Keywords:
// Korean: 학습 기반 매칭, LightGlue
// English: LightGlue, Learned Matching, ONNX
// ============================================================================

}
#endif

// ============================================================================
// Source: code/feature_matching.hpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 특징점, 디스크립터, 매칭 결과의 자료형과 특징 추출 및 매칭 함수를 선언합니다.

#pragma once

#include <opencv2/features.hpp>
#include <string>
#include <vector>

namespace vo {
// 특징점과 그 순서에 대응하는 디스크립터를 저장합니다.
struct Features {
    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descriptors;
    double extraction_ms = 0;
    // 학습 기반 매칭에는 패딩된 모델 입력 좌표를 별도로 사용합니다.
    std::vector<cv::KeyPoint> matcher_keypoints;
    cv::Size matcher_image_size;
};
// 매칭 인덱스는 각각 첫 번째와 두 번째 이미지의 특징점을 가리킵니다.
struct Matches {
    std::vector<cv::DMatch> correspondences;
    std::size_t before_filtering = 0;
    double matching_ms = 0;
};
// 지원하는 검출기로 특징을 추출하고 BF 또는 LightGlue로 대응점을 찾습니다.
Features extract_features(const cv::Mat& bgr, const std::string& method, int max_features = 2000, const std::string& models = "");
Matches match_bf(const Features& first, const Features& second, const std::string& method, float ratio = 0.75f);
Matches match_lightglue(const Features& first, const Features& second, const std::string& method, const std::string& models);
}
#endif

// ============================================================================
// Source: code/ground_truth.cpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 정답 카메라 중심 사이의 거리를 구해 단안 영상에서 추정한 단위 이동 벡터에 곱합니다.

#include "ground_truth.hpp"
#include <cmath>
namespace vo {
// ============================================================================
// Function: apply_ground_truth_scale
//
// Description:
// GT 카메라 중심 간 거리를 추정 이동 방향에 적용한다.
//
// Input:
// - first, second: GT 포즈; pose: 추정 상대 포즈; stationary_threshold: 정지 판정 기준.
//
// Output:
// - ScaledTranslation: GT 이동 크기, 크기가 적용된 이동 및 상태.
// ============================================================================

// Code
ScaledTranslation apply_ground_truth_scale(const kapture::Pose& first, const kapture::Pose& second,
                                           const RelativePose& pose, double stationary_threshold) {
    ScaledTranslation out;
    auto fail = [&](const std::string& status, const std::string& reason) { out.status=status; out.reason=reason; out.translation.release(); return out; };
    if (!std::isfinite(stationary_threshold) || stationary_threshold < 0) return fail("invalid_input", "invalid stationary threshold");
    if (!first.R_cw.allFinite() || !second.R_cw.allFinite() || !first.t_cw.allFinite() || !second.t_cw.allFinite()) return fail("invalid_input", "non-finite ground truth pose");
    const auto valid_rotation = [](const Eigen::Matrix3d& r) {
        return (r.transpose()*r).isApprox(Eigen::Matrix3d::Identity(), 1e-6) && std::abs(r.determinant()-1.0)<1e-6;
    };
    if (!valid_rotation(first.R_cw) || !valid_rotation(second.R_cw)) return fail("invalid_input", "invalid ground truth rotation");
    // Kapture는 월드→카메라 변환이므로 월드 좌표의 카메라 중심은 -Rᵀt입니다.
    const Eigen::Vector3d c1 = first.camera_center(), c2 = second.camera_center();
    out.gt_scale = (c2-c1).norm();
    if (!std::isfinite(out.gt_scale)) return fail("invalid_input", "non-finite ground truth distance");
    out.scale_valid = true;
    if (!pose.success) return fail("pose_unavailable", "relative pose unavailable: " + pose.reason);
    if (out.gt_scale <= stationary_threshold) return fail("stationary", "ground truth movement is at or below the stationary threshold");
    if (pose.translation.rows != 3 || pose.translation.cols != 1 || pose.translation.type() != CV_64F || !cv::checkRange(pose.translation)) return fail("invalid_input", "invalid translation direction");
    const double magnitude=cv::norm(pose.translation);
    if (!std::isfinite(magnitude) || std::abs(magnitude-1.0)>1e-6) return fail("invalid_input", "translation direction is not unit length");
    // 단안 영상에서 알 수 없는 크기만 보완하고 추정 방향은 그대로 유지합니다.
    out.translation = pose.translation * out.gt_scale;
    if (!cv::checkRange(out.translation)) return fail("invalid_input", "scaled translation is not finite");
    out.status = "ok";
    return out;
}

// Keywords:
// Korean: 정답 궤적, 이동 크기
// English: Ground Truth, Translation Scale
// ============================================================================

}
#endif

// ============================================================================
// Source: code/ground_truth.hpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 정답 포즈에서 얻은 이동 거리를 추정 이동 방향에 적용하는 함수와 그 결과 자료형을 선언합니다.

#pragma once
#include "dataset_loader.hpp"
#include "pose_recovery.hpp"
namespace vo {
// 정답 궤적에서 얻은 이동 크기와 이를 적용한 추정 이동을 보관합니다.
struct ScaledTranslation {
    std::string status;
    std::string reason;
    bool scale_valid = false;
    double gt_scale = 0;
    cv::Mat translation; // 다음 카메라 좌표계에서 표현한 크기 적용 이동
};
// GT에서는 카메라 중심 간 거리만 사용합니다. GT의 회전이나 이동 방향은 추정값을 수정하지 않습니다.
ScaledTranslation apply_ground_truth_scale(const kapture::Pose&, const kapture::Pose&, const RelativePose&, double stationary_threshold = 1e-9);
}
#endif

// ============================================================================
// Source: code/opencv_api_probe.cpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 현재 OpenCV에서 ALIKED, DISK, LightGlue의 팩토리 함수를 컴파일하고 링크할 수 있는지 확인합니다.

#include <opencv2/features.hpp>
#include <opencv2/dnn.hpp>
#include <iostream>
// 세 클래스의 팩토리 함수 선언과 링크 가능 여부를 확인합니다.
// ============================================================================
// Function: main
//
// Description:
// OpenCV의 ALIKED, DISK, LightGlue 팩토리 심볼을 확인한다.
//
// Input:
// - 명령행 입력 없음.
//
// Output:
// - int 종료 코드; OpenCV 버전과 팩토리 심볼 상태를 출력한다.
// ============================================================================

// Code
int main() {
    // 함수 주소를 사용해 선언과 링커 심볼을 모두 확인합니다.
    auto volatile a = static_cast<cv::Ptr<cv::ALIKED>(*)(const cv::String&, const cv::ALIKED::Params&)>(&cv::ALIKED::create);
    auto volatile d = static_cast<cv::Ptr<cv::DISK>(*)(const cv::String&, int, float, const cv::Size&, int, int)>(&cv::DISK::create);
    auto volatile l = static_cast<cv::Ptr<cv::LightGlueMatcher>(*)(const cv::String&, float, int, int, int)>(&cv::LightGlueMatcher::create);
    std::cout << CV_VERSION << ": ALIKED=" << bool(a) << " DISK=" << bool(d) << " LightGlue=" << bool(l) << '\n';
}

// Keywords:
// Korean: OpenCV API, 링크 검사
// English: OpenCV API, Link Probe, ALIKED, DISK, LightGlue
// ============================================================================

#endif

// ============================================================================
// Source: code/pose_accumulator.cpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 초기 카메라 포즈에 프레임 간 상대 변환을 순서대로 합성하고, 전이가 실패하면 누적을 중단합니다.

#include "pose_accumulator.hpp"
#include <cmath>
namespace vo {
// ============================================================================
// Function: PoseAccumulator::PoseAccumulator
//
// Description:
// 초기 월드→카메라 포즈로 누적기를 초기화한다.
//
// Input:
// - initial: 초기 GT 포즈.
//
// Output:
// - 초기화된 누적기; 잘못된 초기 포즈는 실패 상태.
// ============================================================================

// Code
PoseAccumulator::PoseAccumulator(const kapture::Pose& initial) {
    if (!initial.R_cw.allFinite() || !initial.t_cw.allFinite() ||
        !(initial.R_cw.transpose()*initial.R_cw).isApprox(Eigen::Matrix3d::Identity(),1e-6) || std::abs(initial.R_cw.determinant()-1)>1e-6) {
        interrupt("invalid initial ground truth pose"); return;
    }
    T_cw_.block<3,3>(0,0)=initial.R_cw;
    T_cw_.block<3,1>(0,3)=initial.t_cw;
}

// Keywords:
// Korean: 포즈 초기화, 월드 좌표
// English: Pose Accumulator, Initialization
// ============================================================================

// 최초 실패 원인을 보존해 이후 프레임에서도 중단 상태를 유지합니다.
// ============================================================================
// Function: PoseAccumulator::interrupt
//
// Description:
// 누적 중단 사유를 기록하고 이후 누적을 차단한다.
//
// Input:
// - reason: 중단 사유.
//
// Output:
// - 반환값 없음; 이미 실패한 상태의 사유는 유지한다.
// ============================================================================

// Code
void PoseAccumulator::interrupt(const std::string& reason) { if (valid_) { valid_=false; reason_=reason; } }

// Keywords:
// Korean: 누적 중단, 오류 상태
// English: Trajectory Interruption, Failure State
// ============================================================================

// ============================================================================
// Function: PoseAccumulator::advance
//
// Description:
// 상대 회전과 크기가 적용된 이동을 누적 포즈에 합성한다.
//
// Input:
// - pose: 상대 포즈; scaled: 크기가 적용된 이동.
//
// Output:
// - bool: 누적 성공 여부; 실패 시 누적 중단.
// ============================================================================

// Code
bool PoseAccumulator::advance(const RelativePose& pose, const ScaledTranslation& scaled) {
    if (!valid_) return false;
    if (!pose.success || scaled.status!="ok") { interrupt("transition failed: " + (scaled.reason.empty()?pose.reason:scaled.reason)); return false; }
    if (pose.rotation.rows!=3 || pose.rotation.cols!=3 || pose.rotation.type()!=CV_64F ||
        scaled.translation.rows!=3 || scaled.translation.cols!=1 || scaled.translation.type()!=CV_64F ||
        !cv::checkRange(pose.rotation) || !cv::checkRange(scaled.translation)) { interrupt("invalid relative transform"); return false; }
    Eigen::Matrix4d relative=Eigen::Matrix4d::Identity();
    for (int i=0;i<3;++i) { relative(i,3)=scaled.translation.at<double>(i,0); for (int j=0;j<3;++j) relative(i,j)=pose.rotation.at<double>(i,j); }
    const Eigen::Matrix3d R=relative.block<3,3>(0,0);
    if (!(R.transpose()*R).isApprox(Eigen::Matrix3d::Identity(),1e-6) || std::abs(R.determinant()-1)>1e-6) { interrupt("invalid relative rotation"); return false; }
    // 이전 월드→카메라 변환의 왼쪽에 현재 상대 변환을 곱합니다.
    const Eigen::Matrix4d next=relative*T_cw_;
    if (!next.allFinite()) { interrupt("non-finite accumulated pose"); return false; }
    T_cw_=next;
    return true;
}

// Keywords:
// Korean: 포즈 누적, 변환 합성
// English: Pose Accumulation, Transform Composition
// ============================================================================

}
#endif

// ============================================================================
// Source: code/pose_accumulator.hpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 프레임 간 상대 포즈를 누적하고 월드→카메라 변환과 카메라 중심을 제공하는 클래스를 선언합니다.

#pragma once
#include "ground_truth.hpp"
#include <Eigen/Geometry>
namespace vo {
// 상대 포즈를 월드→카메라 변환에 순서대로 합성합니다.
class PoseAccumulator {
public:
    explicit PoseAccumulator(const kapture::Pose& initial);
    // 한 번 실패하면 이후 추정치를 GT로 재초기화하지 않고 누적을 중단합니다.
    bool advance(const RelativePose& pose, const ScaledTranslation& scaled);
    void interrupt(const std::string& reason);
    bool valid() const { return valid_; }
    const std::string& reason() const { return reason_; }
    const Eigen::Matrix4d& world_to_camera() const { return T_cw_; }
    // 월드 좌표계의 카메라 중심을 현재 변환에서 계산합니다.
    Eigen::Vector3d camera_center() const { return -T_cw_.block<3,3>(0,0).transpose()*T_cw_.block<3,1>(0,3); }
private:
    Eigen::Matrix4d T_cw_ = Eigen::Matrix4d::Identity();
    bool valid_ = true;
    std::string reason_;
};
}
#endif

// ============================================================================
// Source: code/pose_evaluation.hpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 추정한 상대 포즈를 정답 상대 변환과 비교해 회전 오차와 이동 방향 오차를 도 단위로 계산합니다.

#pragma once

#include "dataset_loader.hpp"
#include "pose_recovery.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace vo {

// 상대 회전 오차와 이동 방향의 각도 오차를 도 단위로 저장합니다.
struct RelativePoseErrors {
    double rotation_degrees;
    std::optional<double> translation_direction_degrees;
};

// 성공한 상대 포즈를 GT 상대 변환과 비교합니다.
// ============================================================================
// Function: evaluate_relative_pose
//
// Description:
// 추정 상대 포즈와 GT를 비교하여 각도 오차를 계산한다.
//
// Input:
// - first, second: GT 포즈; estimate: 성공한 상대 포즈.
//
// Output:
// - RelativePoseErrors: 회전 오차와 선택적인 이동 방향 오차(도).
// ============================================================================

// Code
inline RelativePoseErrors evaluate_relative_pose(const kapture::Pose& first,
                                                const kapture::Pose& second,
                                                const RelativePose& estimate) {
    // 두 월드→카메라 포즈에서 첫 카메라→두 번째 카메라 변환을 구합니다.
    const Eigen::Matrix3d gt_rotation = second.R_cw * first.R_cw.transpose();
    const Eigen::Vector3d gt_translation = second.t_cw - gt_rotation * first.t_cw;
    Eigen::Matrix3d rotation;
    Eigen::Vector3d direction;
    for (int i = 0; i < 3; ++i) {
        direction(i) = estimate.translation.at<double>(i);
        for (int j = 0; j < 3; ++j) rotation(i, j) = estimate.rotation.at<double>(i, j);
    }
    const auto degrees = [](double cosine) {
        return std::acos(std::clamp(cosine, -1.0, 1.0)) * 180.0 / CV_PI;
    };
    RelativePoseErrors errors{degrees(((rotation * gt_rotation.transpose()).trace() - 1.0) / 2.0),
                              std::nullopt};
    // 정지한 경우에는 정답 이동 방향이 정의되지 않습니다.
    if (gt_translation.norm() > 1e-9) {
        errors.translation_direction_degrees = degrees(direction.dot(gt_translation.normalized()));
    }
    return errors;
}

// Keywords:
// Korean: 포즈 평가, 회전 오차, 이동 방향
// English: Pose Evaluation, Rotation Error, Translation Direction
// ============================================================================


}  // namespace vo
#endif

// ============================================================================
// Source: code/pose_recovery.cpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 본질 행렬에서 상대 회전과 단위 이동 방향을 복원하고, 삼각측량한 점의 깊이와 관측 시차를 검사합니다.

#include "pose_recovery.hpp"
#include <opencv2/geometry.hpp>
#include <algorithm>
#include <cmath>

namespace vo {
// ============================================================================
// Function: recover_relative_pose
//
// Description:
// 본질 행렬에서 상대 회전과 이동 방향을 복원하고 깊이와 시차를 검사한다.
//
// Input:
// - a, b: 특징; matches: 대응점; c: 보정; e: 본질 행렬 결과; min_parallax: 최소 시차(도).
//
// Output:
// - RelativePose: 회전, 단위 이동 방향, 마스크와 실패 사유.
// ============================================================================

// Code
RelativePose recover_relative_pose(const Features& a, const Features& b, const Matches& matches,
                                   const kapture::Calibration& c, const EssentialResult& e, double min_parallax) {
    RelativePose result;
    auto fail = [&](const std::string& reason) { result.reason=reason; result.rotation.release(); result.translation.release(); result.cheirality_mask.release(); result.inliers=0; return result; };
    if (!e.success) return fail("essential matrix unavailable: " + e.reason);
    if (e.matrix.rows != 3 || e.matrix.cols != 3 || !cv::checkRange(e.matrix) || e.inlier_mask.type()!=CV_8U || e.inlier_mask.total()!=matches.correspondences.size()) return fail("invalid essential matrix or mask");
    if (!std::isfinite(min_parallax) || min_parallax < 0 || !std::isfinite(c.fx) || !std::isfinite(c.fy) || c.fx<=0 || c.fy<=0) return fail("invalid calibration or parallax threshold");
    std::vector<cv::Point2d> p1,p2,n1,n2;
    for (const auto& m : matches.correspondences) {
        if (m.queryIdx<0 || m.trainIdx<0 || m.queryIdx>=static_cast<int>(a.keypoints.size()) || m.trainIdx>=static_cast<int>(b.keypoints.size())) return fail("invalid match index");
        const auto x=a.keypoints[m.queryIdx].pt, y=b.keypoints[m.trainIdx].pt;
        if (!std::isfinite(x.x) || !std::isfinite(x.y) || !std::isfinite(y.x) || !std::isfinite(y.y)) return fail("non-finite keypoint");
        p1.emplace_back(x.x,x.y); p2.emplace_back(y.x,y.y);
    }
    try {
        double kd[]={c.fx,0,c.cx,0,c.fy,c.cy,0,0,1}, dd[]={c.k1,c.k2,c.p1,c.p2};
        cv::Mat K(3,3,CV_64F,kd), dist(1,4,CV_64F,dd);
        cv::undistortPoints(p1,n1,K,dist); cv::undistortPoints(p2,n2,K,dist);
        result.cheirality_mask=e.inlier_mask.clone(); // RANSAC 마스크를 보존하면서 전방 점 검사 결과를 받습니다.
        result.inliers=cv::recoverPose(e.matrix,n1,n2,result.rotation,result.translation,1.0,cv::Point2d(0,0),result.cheirality_mask);
        result.measured_inliers = result.inliers;
        if (result.inliers<8) return fail("fewer than 8 cheirality inliers");
        if (result.inliers < cv::countNonZero(e.inlier_mask)*0.5) return fail("fewer than half of RANSAC inliers pass cheirality");
        if (result.rotation.rows!=3 || result.rotation.cols!=3 || result.translation.total()!=3 || !cv::checkRange(result.rotation) || !cv::checkRange(result.translation)) return fail("invalid pose output");
        cv::Mat R; result.rotation.convertTo(R,CV_64F); cv::Mat t; result.translation.convertTo(t,CV_64F);
        cv::Mat orthogonality=R.t()*R-cv::Mat::eye(3,3,CV_64F);
        const double tn=cv::norm(t);
        if (cv::norm(orthogonality)>1e-6 || std::abs(cv::determinant(R)-1)>1e-6) return fail("invalid rotation matrix");
        if (!std::isfinite(tn) || std::abs(tn-1)>1e-6) return fail("translation direction is not unit length");
        // 두 관측 광선을 같은 좌표계에서 비교해 회전을 제거한 시차를 구합니다.
        std::vector<double> angles;
        for (size_t i=0;i<n1.size();++i) {
            if (!result.cheirality_mask.at<uchar>(static_cast<int>(i))) continue;
            cv::Vec3d r1(n1[i].x,n1[i].y,1), r2(n2[i].x,n2[i].y,1);
            cv::Mat ray2=(cv::Mat_<double>(3,1));
            ray2.at<double>(0)=r2[0]; ray2.at<double>(1)=r2[1]; ray2.at<double>(2)=1;
            cv::Mat rotated=R.t()*ray2;
            cv::Vec3d q(rotated.at<double>(0),rotated.at<double>(1),rotated.at<double>(2));
            const double cosine=std::clamp(r1.dot(q)/(cv::norm(r1)*cv::norm(q)),-1.0,1.0);
            angles.push_back(std::acos(cosine)*180.0/CV_PI);
        }
        if (angles.size()!=static_cast<size_t>(result.inliers)) return fail("invalid cheirality mask");
        // 시차의 중앙값이 너무 작으면 이동 방향이 불안정하므로 실패로 처리합니다.
        const auto middle=angles.begin()+angles.size()/2; std::nth_element(angles.begin(),middle,angles.end());
        result.median_parallax_degrees=*middle;
        if (!std::isfinite(result.median_parallax_degrees) || result.median_parallax_degrees<min_parallax) return fail("insufficient parallax");
        result.rotation=R; result.translation=t; result.success=true; return result;
    } catch (const cv::Exception& ex) { return fail(ex.what()); }
}

// Keywords:
// Korean: 상대 포즈, 삼각측량, 시차
// English: Relative Pose, Cheirality, Parallax
// ============================================================================

}
#endif

// ============================================================================
// Source: code/pose_recovery.hpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 프레임 간 상대 포즈 복원 함수와 회전, 단위 이동 방향, 검증 결과를 담는 자료형을 선언합니다.

#pragma once
#include "essential_estimator.hpp"
namespace vo {
// 복원된 상대 회전, 단위 이동 방향과 전방 점 검사 결과입니다.
struct RelativePose {
    bool success = false;
    std::string reason;
    cv::Mat rotation, translation, cheirality_mask;
    int inliers = 0;
    std::optional<int> measured_inliers;
    double median_parallax_degrees = 0;
};
// p_{c(k+1)} = R p_{c(k)} + t; 이동 벡터의 크기는 미정입니다.
RelativePose recover_relative_pose(const Features&, const Features&, const Matches&, const kapture::Calibration&, const EssentialResult&, double min_parallax_degrees = 0.1);
}
#endif

// ============================================================================
// Source: code/rerun_vo_visualizer.cpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 특징점 매칭, 정답·추정 카메라 포즈와 궤적, 평가 지표를 Rerun에 기록합니다.

#include "rerun_vo_visualizer.hpp"
#include "pose_evaluation.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <iomanip>
#include <sstream>
namespace vo {
namespace {
// ============================================================================
// Function: vec
//
// Description:
// Eigen 3차원 벡터를 Rerun float 벡터로 변환한다.
//
// Input:
// - p: Eigen 3차원 벡터.
//
// Output:
// - Rerun Vec3D.
// ============================================================================

// Code
rerun::encodings::Vec3D vec(const Eigen::Vector3d& p) { return {float(p.x()),float(p.y()),float(p.z())}; }

// Keywords:
// Korean: 벡터 변환, Rerun
// English: Vector Conversion, Eigen, Rerun
// ============================================================================

const rerun::Color gt_color(0,220,180), est_color(255,110,30);
// ============================================================================
// Function: image
//
// Description:
// BGR 영상을 JPEG로 인코딩해 Rerun에 기록한다.
//
// Input:
// - rec: 기록 스트림; path: 엔티티 경로; bgr: 이미지.
//
// Output:
// - 반환값 없음; 인코딩 실패 시 예외.
// ============================================================================

// Code
void image(const rerun::RecordingStream& rec,const std::string& path,const cv::Mat& bgr) {
    std::vector<unsigned char> bytes;
    if (!cv::imencode(".jpg",bgr,bytes)) throw std::runtime_error("Cannot encode Rerun image");
    rec.log(path,rerun::EncodedImage::from_bytes(std::move(bytes),"image/jpeg"));
}

// Keywords:
// Korean: 이미지, JPEG, 시각화
// English: Image, JPEG, Rerun
// ============================================================================

}
// 출력 인자에 따라 라이브 뷰어를 열거나 기록 파일을 저장합니다.
// ============================================================================
// Function: RerunVisualizer::RerunVisualizer
//
// Description:
// 뷰어 또는 RRD 출력을 열고 블루프린트를 적용한다.
//
// Input:
// - output: 출력 경로 또는 뷰어 지정; blueprint: 블루프린트 경로.
//
// Output:
// - 초기화된 시각화 객체; 오류 시 예외.
// ============================================================================

// Code
RerunVisualizer::RerunVisualizer(const std::string& output,const std::string& blueprint) {
    if (output=="--viewer") rec_.spawn().throw_on_failure();
    else rec_.save(output).throw_on_failure();
    rec_.try_log_file_from_path(blueprint).throw_on_failure();
}

// Keywords:
// Korean: Rerun, 블루프린트
// English: Rerun, Viewer, Blueprint, RRD
// ============================================================================

// ============================================================================
// Function: RerunVisualizer::trajectory
//
// Description:
// 카메라 중심을 궤적에 추가하여 기록한다.
//
// Input:
// - path: 엔티티 경로; center: 월드 좌표 중심; color: 표시 색상.
//
// Output:
// - 반환값 없음; 내부 궤적과 Rerun 기록을 갱신한다.
// ============================================================================

// Code
void RerunVisualizer::trajectory(const std::string& path,const Eigen::Vector3d& center,rerun::Color color) {
    auto& points=paths_[path]; points.push_back(vec(center));
    rec_.log(path,rerun::LineStrips3D({rerun::components::LineStrip3D(points)}).with_colors({color}).with_radii({0.01f}));
    std::vector<rerun::Position3D> positions;
    for (auto p:points) positions.emplace_back(p);
    rec_.log(path+"/positions",rerun::Points3D(positions).with_colors({color}).with_radii({0.025f}));
}

// Keywords:
// Korean: 카메라 궤적, 시각화
// English: Trajectory, Camera Center, Rerun
// ============================================================================

// ============================================================================
// Function: RerunVisualizer::camera
//
// Description:
// 카메라 포즈와 축을 Rerun에 표시한다.
//
// Input:
// - path: 엔티티 경로; pose: 월드→카메라 포즈; color: 표시 색상.
//
// Output:
// - 반환값 없음; 카메라 원점과 축을 기록한다.
// ============================================================================

// Code
void RerunVisualizer::camera(const std::string& path,const kapture::Pose& pose,rerun::Color color) {
    // 월드→카메라 회전의 전치로 카메라 축을 월드 좌표계에 표시합니다.
    const Eigen::Vector3d center=pose.camera_center(); const Eigen::Matrix3d orientation=pose.R_cw.transpose();
    rec_.log(path+"/highlight",rerun::Points3D({rerun::Position3D(vec(center))}).with_colors({color}).with_radii({0.07f}));
    std::vector<rerun::Position3D> origins(3,rerun::Position3D(vec(center)));
    std::vector<rerun::Vector3D> axes;
    for(int i=0;i<3;++i) axes.emplace_back(vec(orientation.col(i)*0.3));
    rec_.log(path+"/axes",rerun::Arrows3D::from_vectors(axes).with_origins(origins).with_colors({rerun::Color(255,0,0),rerun::Color(0,255,0),rerun::Color(0,100,255)}).with_radii({0.01f}));
}

// Keywords:
// Korean: 카메라 포즈, 좌표축
// English: Camera Pose, Axes, Rerun
// ============================================================================

// ============================================================================
// Function: RerunVisualizer::initial
//
// Description:
// 초기 프레임의 GT 카메라와 궤적을 기록한다.
//
// Input:
// - name: 조합 이름; f: 초기 프레임; individual: 독립 구간 모드.
//
// Output:
// - 반환값 없음; 초기 시각화 상태를 기록한다.
// ============================================================================

// Code
void RerunVisualizer::initial(const std::string& name, const kapture::Frame& f, bool individual) {
    const auto frame = kapture::DatasetLoader::start_frame_index;
    rec_.set_time_sequence("frame_index", frame);
    const std::string root="vo/"+name;
    camera(root+"/world/gt/current",f.ground_truth,gt_color);
    trajectory(root+"/world/gt/trajectory",f.ground_truth.camera_center(),gt_color);
    if (!individual) {
        camera(root+"/world/estimated/current",f.ground_truth,est_color);
        trajectory(root+"/world/estimated/trajectory",f.ground_truth.camera_center(),est_color);
    }
    std::ostringstream info;
    info << "Mode: " << (individual ? "individual" : "accumulated")
         << "\nCamera: " << kapture::DatasetLoader::camera_id
         << "\nInitial GT frame: " << frame << ". Select frame " << frame + 1 << " or later for a pair.";
    rec_.log(root+"/info",rerun::TextDocument(info.str()));
    rec_.log(root+"/matches",rerun::Clear(true));
}

// Keywords:
// Korean: 초기 프레임, 정답 포즈
// English: Initial Frame, Ground Truth, Rerun
// ============================================================================

// ============================================================================
// Function: RerunVisualizer::pair
//
// Description:
// 프레임 쌍의 매칭, 추정 결과와 궤적을 기록한다.
//
// Input:
// - name, frame: 조합과 프레임; a, b: 프레임; 특징, 매칭, 추정 및 스케일 결과; estimate, reason, individual: 상태와 모드.
//
// Output:
// - 반환값 없음; Rerun 엔티티와 궤적을 갱신한다.
// ============================================================================

// Code
void RerunVisualizer::pair(const std::string& name,std::size_t frame,const kapture::Frame& a,const kapture::Frame& b,
 const Features& f1,const Features& f2,const Matches& m,const EssentialResult& e,const RelativePose& pose,
 const ScaledTranslation& scale, const std::optional<kapture::Pose>& estimate,
 const std::string& reason, bool individual) {
    rec_.set_time_sequence("frame_index",frame);
    const std::string root="vo/"+name;
    // 원본 비율을 유지한 두 이미지를 붙이고 RANSAC 판정에 따라 선 색상을 구분합니다.
    cv::Mat canvas; cv::hconcat(a.bgr,b.bgr,canvas);
    for(size_t i=0;i<m.correspondences.size();++i) {
        const auto& match=m.correspondences[i]; const auto x=f1.keypoints.at(match.queryIdx).pt;
        auto y=f2.keypoints.at(match.trainIdx).pt; y.x+=a.bgr.cols;
        const cv::Scalar color=!e.success?cv::Scalar(0,220,255):e.inlier_mask.at<uchar>(int(i))?cv::Scalar(0,220,0):cv::Scalar(0,0,255);
        cv::line(canvas,x,y,color,1); cv::circle(canvas,x,3,color,1); cv::circle(canvas,y,3,color,1);
    }
    cv::putText(canvas,name+" pair "+std::to_string(frame-1)+" -> "+std::to_string(frame)+" matches="+std::to_string(m.correspondences.size()),{20,45},cv::FONT_HERSHEY_SIMPLEX,1,{255,255,255},2);
    image(rec_,root+"/matches",canvas);

    camera(root+"/world/gt/current",b.ground_truth,gt_color);
    trajectory(root+"/world/gt/trajectory",b.ground_truth.camera_center(),gt_color);
    if (estimate) {
        camera(root+"/world/estimated/current", *estimate, est_color);
        if (individual) {
            // 프레임마다 별도 엔티티에 기록해 이전 선분을 유지하고 서로 연결하지 않습니다.
            const auto path = root + "/world/estimated/segments/" + std::to_string(frame);
            std::vector<rerun::encodings::Vec3D> endpoints{
                vec(a.ground_truth.camera_center()), vec(estimate->camera_center())};
            rec_.log(path, rerun::LineStrips3D({rerun::components::LineStrip3D(endpoints)})
                               .with_colors({est_color}).with_radii({0.01f}));
        } else {
            trajectory(root+"/world/estimated/trajectory", estimate->camera_center(), est_color);
        }
    } else {
        rec_.log(root+"/world/estimated/current",rerun::Clear(true));
    }
    std::ostringstream info; info<<std::setprecision(12);
    info<<"Mode: "<<(individual?"individual":"accumulated")<<"\nConfiguration: "<<name<<"\nCamera: "<<kapture::DatasetLoader::camera_id<<"\nFrame pair: "<<frame-1<<" -> "<<frame<<"\nTimestamps: "<<a.timestamp<<" -> "<<b.timestamp
        <<"\nKeypoints: "<<f1.keypoints.size()<<" / "<<f2.keypoints.size()<<"\nMatches before/after: "<<m.before_filtering<<" / "<<m.correspondences.size()
        <<"\nRANSAC inliers: "<<e.inliers<<" ratio="<<(m.correspondences.empty()?0.0:double(e.inliers)/m.correspondences.size())
        <<"\nEssential status: "<<(e.success?"ok":e.reason)<<"\nPose status: "<<(pose.success?"ok":pose.reason)
        <<"\nScale status: "<<scale.status<<" "<<scale.reason<<"\nGT scale (dataset units): ";
    if(scale.scale_valid) info<<scale.gt_scale; else info<<"unavailable";
    info<<"\nTranslation direction: "; if(pose.success) info<<pose.translation.t(); else info<<"unavailable";
    info<<(individual?"\nIndividual segment: ":"\nAccumulation: ")<<(estimate?"ok":reason)
        <<"\nMedian parallax degrees: "<<pose.median_parallax_degrees;
    // GT 상대 변환은 평가에만 사용하며 추정 모듈로 전달하지 않습니다.
    if(pose.success) {
        const auto errors = evaluate_relative_pose(a.ground_truth, b.ground_truth, pose);
        info<<"\nRelative rotation error degrees: "<<errors.rotation_degrees;
        if(errors.translation_direction_degrees) info<<"\nTranslation direction error degrees: "<<*errors.translation_direction_degrees;
        else info<<"\nTranslation direction error: unavailable (stationary GT)";
    } else info<<"\nRotation / translation direction errors: unavailable";
    if (individual && estimate) {
        info << "\nGT starting center: " << a.ground_truth.camera_center().transpose()
             << "\nGT ending center: " << b.ground_truth.camera_center().transpose()
             << "\nEstimated ending center: " << estimate->camera_center().transpose()
             << "\nGT-anchored endpoint error (dataset units): "
             << (estimate->camera_center() - b.ground_truth.camera_center()).norm();
    }
    rec_.log(root+"/info",rerun::TextDocument(info.str()));
}

// Keywords:
// Korean: 매칭, 상대 포즈, 궤적
// English: Matches, Relative Pose, Trajectory, Rerun
// ============================================================================

// 실패한 프레임에서는 이전 추정 표시를 지우고 정답 궤적은 계속 기록합니다.
// ============================================================================
// Function: RerunVisualizer::failure
//
// Description:
// 처리에 실패한 프레임과 오류 사유를 기록한다.
//
// Input:
// - name: 조합 이름; frame: 프레임 번호; b: 프레임; reason: 실패 사유.
//
// Output:
// - 반환값 없음; 실패 상태를 Rerun에 기록한다.
// ============================================================================

// Code
void RerunVisualizer::failure(const std::string& name,std::size_t frame,const kapture::Frame& b,const std::string& reason) {
    rec_.set_time_sequence("frame_index",frame); const std::string root="vo/"+name;
    rec_.log(root+"/matches",rerun::Clear(true));
    rec_.log(root+"/world/estimated/current",rerun::Clear(true));
    camera(root+"/world/gt/current",b.ground_truth,gt_color);
    trajectory(root+"/world/gt/trajectory",b.ground_truth.camera_center(),gt_color);
    rec_.log(root+"/info",rerun::TextDocument("Frame "+std::to_string(frame)+" timestamp="+std::to_string(b.timestamp)+"\nProcessing failed: "+reason));
}

// Keywords:
// Korean: 실패 상태, 시각화
// English: Failure Status, Rerun
// ============================================================================

}
#endif

// ============================================================================
// Source: code/rerun_vo_visualizer.hpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 프레임별 매칭과 포즈 추정 결과를 Rerun 뷰어 또는 기록 파일로 보내는 클래스를 선언합니다.

#pragma once
#include "pose_accumulator.hpp"
#include <rerun.hpp>
#include <map>
#include <optional>
namespace vo {
// 이미지 매칭, 카메라 포즈와 궤적을 Rerun 기록 또는 뷰어에 표시합니다.
class RerunVisualizer {
public:
    RerunVisualizer(const std::string& output, const std::string& blueprint);
    void initial(const std::string& name, const kapture::Frame&, bool individual);
    void pair(const std::string& name, std::size_t frame, const kapture::Frame&, const kapture::Frame&,
              const Features&, const Features&, const Matches&, const EssentialResult&, const RelativePose&,
              const ScaledTranslation&, const std::optional<kapture::Pose>& estimate,
              const std::string& reason, bool individual);
    void failure(const std::string& name, std::size_t frame, const kapture::Frame&, const std::string& reason);
private:
    rerun::RecordingStream rec_{"essential_matrix_vo"};
    std::map<std::string,std::vector<rerun::encodings::Vec3D>> paths_;
    void camera(const std::string& path, const kapture::Pose&, rerun::Color color);
    void trajectory(const std::string& path, const Eigen::Vector3d&, rerun::Color color);
};
}
#endif

// ============================================================================
// Source: code/visual_odometry_main.cpp
// ============================================================================

#if 0  // 원본 파일별 코드; 독립적인 번역 단위로 사용
// 시각 오도메트리 실행 진입점으로, 인접 프레임의 특징 매칭과 포즈 추정을 실행하고 결과를 저장·시각화합니다.

#include "dataset_loader.hpp"
#include "feature_matching.hpp"
#include "essential_estimator.hpp"
#include "pose_recovery.hpp"
#include "ground_truth.hpp"
#include "pose_accumulator.hpp"
#include "pose_evaluation.hpp"
#include "rerun_vo_visualizer.hpp"

#include <opencv2/imgcodecs.hpp>
#include <filesystem>
#include <chrono>
#include <memory>
#include <fstream>
#include <iomanip>
#include <map>
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace fs = std::filesystem;
namespace {
// 매칭 JPG의 선 굵기(픽셀). 값을 바꾼 뒤 다시 빌드하세요.
constexpr int kMatchLineThickness = 10;
constexpr int kMaxFeatures = 1000;
static_assert(kMatchLineThickness > 0, "Match line thickness must be positive");

// 아래 값 하나를 "accumulated" 또는 "individual"로 바꾼 뒤 다시 빌드하세요.
// "accumulated": 기존 방식입니다. 첫 프레임의 GT 포즈로 초기화하고 성공한 상대 변환을
// 순서대로 누적합니다. 전이가 실패하면 궤적을 중단하며 자동으로 다시 연결하지 않습니다.
// "individual": 프레임 쌍마다 첫 프레임의 GT 포즈에서 독립적으로 시작합니다.
// 기존 GT 이동 크기를 추정 이동 방향에 적용하고, 복원된 상대 회전과 이동으로 끝 포즈를 계산합니다.
// 성공한 쌍만 독립 선분으로 표시합니다. 선분들을 하나의 궤적으로 연결하지 않으며,
// 앞선 쌍이 실패해도 이후 프레임 쌍을 계속 처리합니다.
constexpr std::string_view kTrajectoryMode = "accumulated";

struct Config { const char* feature; const char* matcher; };
using Clock = std::chrono::steady_clock;
struct Timer {
    double& ms;
    Clock::time_point start = Clock::now();
    bool running = true;
    void stop() { if (running) { ms += std::chrono::duration<double, std::milli>(Clock::now() - start).count(); running = false; } }
    void resume() { if (!running) { start = Clock::now(); running = true; } }
    ~Timer() { stop(); }
};
// ============================================================================
// Function: timed
//
// Description:
// 호출 가능한 작업을 실행하고 소요 시간을 누적한다.
//
// Input:
// - ms: 시간 누적 변수; f: 호출 가능한 작업.
//
// Output:
// - f의 반환값; Timer가 경과 시간을 밀리초로 기록한다.
// ============================================================================

// Code
template<class F> auto timed(double& ms, F&& f) { Timer timer{ms}; return f(); }

// Keywords:
// Korean: 시간 측정, 콜백
// English: Timing, Callable, RAII
// ============================================================================

struct Performance { double extract1 = 0, extract2 = 0, match = 0, essential = 0, pose = 0, scale = 0, accumulation = 0, total = 0; };
struct PairStats {
    std::optional<std::size_t> keypoints1, keypoints2, before, matches;
    std::optional<int> ransac, cheirality;
    std::string essential_status, pose_status, reason;
};
struct PerformanceSummary { std::size_t pairs = 0, successful = 0; double total = 0; };

// 쉼표나 따옴표가 포함된 문자열도 CSV의 한 필드로 저장합니다.
// ============================================================================
// Function: write_csv_text
//
// Description:
// 문자열을 따옴표로 감싸 CSV 필드로 기록한다.
//
// Input:
// - out: 출력 스트림; value: 문자열.
//
// Output:
// - 반환값 없음; 따옴표를 이스케이프하여 기록한다.
// ============================================================================

// Code
void write_csv_text(std::ostream& out, const std::string& value) {
    out << '"';
    for (char ch : value) {
        if (ch == '"') out << '"';
        out << ch;
    }
    out << '"';
}

// Keywords:
// Korean: CSV, 이스케이프
// English: CSV, Escaping
// ============================================================================


// 독립 프레임 쌍의 시작점, 끝점과 평가 오차를 한 행에 기록합니다.
// ============================================================================
// Function: write_individual_segment
//
// Description:
// 독립 프레임 쌍의 GT 및 추정 선분과 오차를 기록한다.
//
// Input:
// - out: CSV 스트림; config, frame, first, second: 조합과 프레임; pose_status, scale, estimate, reason, errors: 추정 및 평가 결과.
//
// Output:
// - 반환값 없음; CSV 한 행을 쓰고 실패하면 예외.
// ============================================================================

// Code
void write_individual_segment(std::ostream& out, const Config& config, std::size_t frame,
                              const kapture::Frame& first, const kapture::Frame& second,
                              const char* pose_status, const vo::ScaledTranslation& scale,
                              const std::optional<kapture::Pose>& estimate,
                              const std::string& reason,
                              const std::optional<vo::RelativePoseErrors>& errors) {
    const Eigen::Vector3d start = first.ground_truth.camera_center();
    const Eigen::Vector3d end = second.ground_truth.camera_center();
    out << std::setprecision(17) << frame - 1 << ',' << frame << ','
        << first.timestamp << ',' << second.timestamp << ',' << config.feature << ','
        << config.matcher << ',' << pose_status << ',' << (estimate ? "ok" : "failed") << ',';
    write_csv_text(out, reason);
    out << ',' << start.x() << ',' << start.y() << ',' << start.z()
        << ',' << end.x() << ',' << end.y() << ',' << end.z() << ',';
    if (estimate) {
        const Eigen::Vector3d center = estimate->camera_center();
        out << center.x() << ',' << center.y() << ',' << center.z();
    } else {
        out << ",,";
    }
    out << ',';
    if (scale.scale_valid) out << scale.gt_scale;
    out << ',';
    if (errors) out << errors->rotation_degrees;
    out << ',';
    if (errors && errors->translation_direction_degrees) out << *errors->translation_direction_degrees;
    out << ',';
    if (estimate) out << (estimate->camera_center() - end).norm();
    out << '\n';
    if (!out) throw std::runtime_error("Failed writing individual segment");
}

// Keywords:
// Korean: 독립 선분, GT, 오차
// English: Individual Segment, Ground Truth, Pose Error, CSV
// ============================================================================


// 후속 단계에서 재사용할 수 있도록 특징점, 디스크립터와 매칭을 저장합니다.
// ============================================================================
// Function: save_result
//
// Description:
// 프레임 쌍의 특징, 매칭과 포즈 결과를 파일에 저장한다.
//
// Input:
// - path: 출력 파일; a, b: 프레임; f1, f2, matches, essential, pose, scaled: 처리 결과.
//
// Output:
// - 반환값 없음; OpenCV FileStorage로 기록하고 실패하면 예외.
// ============================================================================

// Code
void save_result(const fs::path& path, const kapture::Frame& a, const kapture::Frame& b,
                 const vo::Features& f1, const vo::Features& f2, const vo::Matches& matches, const vo::EssentialResult& essential, const vo::RelativePose& pose, const vo::ScaledTranslation& scaled) {
    cv::FileStorage out(path.string(), cv::FileStorage::WRITE);
    if (!out.isOpened()) throw std::runtime_error("Cannot open result file: " + path.string());
    // FileStorage에서 이식 가능한 int64 스칼라를 지원하지 않으므로 문자열로 저장합니다.
    out << "timestamp_first" << std::to_string(a.timestamp) << "timestamp_second" << std::to_string(b.timestamp);
    out << "image_first" << a.image_path.string() << "image_second" << b.image_path.string();
    out << "keypoints_first" << f1.keypoints << "keypoints_second" << f2.keypoints;
    out << "descriptors_first" << f1.descriptors << "descriptors_second" << f2.descriptors;
    out << "matches" << "[";
    for (const auto& m : matches.correspondences)
        out << "{" << "query_index" << m.queryIdx << "train_index" << m.trainIdx << "distance" << m.distance << "}";
    out << "]";
    out << "essential_status" << (essential.success ? "ok" : "failed") << "essential_reason" << essential.reason;
    out << "essential_matrix" << essential.matrix << "inlier_mask" << essential.inlier_mask;
    out << "inlier_count" << essential.inliers << "ransac_threshold_normalized" << essential.normalized_threshold;
    out << "pose_status" << (pose.success ? "ok" : "failed") << "pose_reason" << pose.reason;
    out << "relative_rotation" << pose.rotation << "translation_direction" << pose.translation;
    out << "cheirality_mask" << pose.cheirality_mask << "cheirality_inliers" << pose.inliers << "median_parallax_degrees" << pose.median_parallax_degrees;
    out << "scale_status" << scaled.status << "scale_reason" << scaled.reason << "gt_scale_valid" << int(scaled.scale_valid);
    if (scaled.scale_valid) out << "gt_scale" << scaled.gt_scale;
    out << "scaled_translation" << scaled.translation;
    out.release();
    if (!fs::exists(path) || fs::file_size(path) == 0) throw std::runtime_error("Failed to write " + path.string());
}

// Keywords:
// Korean: 결과 저장, 매칭, 포즈
// English: FileStorage, Matches, Essential Matrix, Pose
// ============================================================================

}
// ============================================================================
// Function: main
//
// Description:
// 인자를 해석하고 프레임별 VO, 벤치마크, 결과 저장과 시각화를 실행한다.
//
// Input:
// - argc, argv: 데이터셋과 출력 경로, 모델, 프레임 쌍 수, 시각화 및 벤치마크 옵션.
//
// Output:
// - int 종료 코드; CSV, 이미지, 결과 파일과 RRD를 출력할 수 있다.
// ============================================================================

// Code
int main(int argc, char** argv) {
    if (argc > 9) {
        std::cerr << "Usage: " << argv[0] << " [dataset_root] [output_directory] [models_directory] [pair_count] [recording.rrd|--viewer|--benchmark] [SIFT_BF|ORB_BF|ALIKED_BF|DISK_BF|ALIKED_LightGlue|DISK_LightGlue] [warmup_passes] [repetitions]\n";
        return 1;
    }
    try {
        if (kTrajectoryMode != "accumulated" && kTrajectoryMode != "individual") {
            throw std::invalid_argument("Invalid kTrajectoryMode: '" + std::string(kTrajectoryMode)
                                        + "'. Use 'accumulated' or 'individual'.");
        }
        const bool benchmark = argc > 5 && std::string(argv[5]) == "--benchmark";
        if (argc > 6 && !benchmark) throw std::invalid_argument("Configuration selection requires --benchmark");
        const std::string selected = argc > 6 ? argv[6] : "";
        if (benchmark && selected.empty()) throw std::invalid_argument("Select one configuration, or use tools/benchmark.py to run all configurations in separate processes");
        auto count_arg = [&](int index, unsigned long fallback, bool allow_zero) {
            if (argc <= index) return fallback;
            const std::string value = argv[index];
            if (value.empty() || value.find_first_not_of("0123456789") != std::string::npos) throw std::invalid_argument("Invalid benchmark pass count");
            const auto n = std::stoul(value);
            if ((!allow_zero && n == 0) || n > 100000) throw std::invalid_argument("Invalid benchmark pass count");
            return n;
        };
        if (!benchmark && argc > 7) throw std::invalid_argument("Pass counts require --benchmark");
        const auto warmups = benchmark ? count_arg(7, 1, true) : 0;
        const auto repetitions = benchmark ? count_arg(8, 10, false) : 1;
        const auto initialization_start = Clock::now();
        const bool individual = kTrajectoryMode == "individual";
        const kapture::DatasetLoader dataset(argc > 1 ? argv[1] : "../dataset");
        fs::path output = argc > 2 ? argv[2] : "vo_results";
        if (individual) output /= kTrajectoryMode;
        const std::string models = argc > 3 ? argv[3] : VO_MODELS_DIRECTORY;
        const auto pair_count = argc > 4 ? std::stoul(argv[4]) : dataset.size() - 1;
        if (pair_count == 0 || pair_count >= dataset.size()) throw std::invalid_argument("pair_count must be 1..9");
        fs::create_directories(output);
        std::ofstream summary(benchmark ? fs::path("/dev/null") : output / "summary.csv");
        if (!summary) throw std::runtime_error("Cannot write summary.csv");
        summary << "pair,first_timestamp,second_timestamp,extractor,matcher,status,keypoints_first,keypoints_second,matches_before,matches_after,extract_first_ms,extract_second_ms,match_ms,essential_status,inliers,inlier_ratio,essential_reason,pose_status,pose_inliers,median_parallax_degrees,pose_reason,scale_status,gt_scale,scale_reason,reason\n";
        summary << std::fixed << std::setprecision(3);
        fs::path recording = argc > 5 ? fs::path(argv[5]) : output / "visual_odometry.rrd";
        if (!benchmark && individual && argc > 5 && recording != "--viewer") {
            recording = recording.parent_path() / kTrajectoryMode / recording.filename();
            fs::create_directories(recording.parent_path());
        }
        std::unique_ptr<vo::RerunVisualizer> viewer;
        if (!benchmark) viewer = std::make_unique<vo::RerunVisualizer>(recording.string(), VO_BLUEPRINT);
        auto first = dataset.load_frame(0);
        // 각 특징 추출기와 호환되는 매칭 방법을 비교합니다.
        const Config configs[] = {{"SIFT", "BF"}, {"ORB", "BF"}, {"ALIKED", "BF"},
                                  {"DISK", "BF"}, {"ALIKED", "LightGlue"}, {"DISK", "LightGlue"}};
        if (!selected.empty()) {
            bool found = false;
            for (const auto& config : configs) if (selected == std::string(config.feature) + "_" + config.matcher) found = true;
            if (!found) throw std::invalid_argument("Unknown benchmark configuration: " + selected);
        }
        if (benchmark && (fs::exists(output / "performance_pairs.csv") || fs::exists(output / "performance_summary.csv") || fs::exists(output / "performance_repetitions.csv") || fs::exists(output / "initialization.csv") || fs::exists(output / "benchmark_statistics.csv")))
            throw std::runtime_error("Benchmark output already exists; choose a new output directory");
        std::ofstream perf_pairs(output / "performance_pairs.csv"), perf_summary(output / "performance_summary.csv");
        if (!perf_pairs || !perf_summary) throw std::runtime_error("Cannot write performance CSV files");
        if (benchmark) perf_pairs << "repetition,";
        perf_pairs << "pair,extractor,matcher,status,extract_first_ms,extract_second_ms,match_ms,essential_ms,pose_ms,scale_ms,accumulation_ms,total_algorithm_ms";
        if (benchmark) perf_pairs << ",keypoints_first,keypoints_second,matches_before,matches_after,ransac_inliers,inlier_ratio,cheirality_inliers,essential_status,pose_status,failure_reason";
        perf_pairs << '\n' << std::fixed << std::setprecision(6);
        if (benchmark) perf_summary << "extractor,matcher,stage,repetitions,mean_ms,median_ms,min_ms,max_ms,stddev_ms\n";
        else perf_summary << "extractor,matcher,processed_pairs,successful_pairs,failed_pairs,total_algorithm_ms,average_algorithm_ms,cpu_instructions,flops,measurement_method,measurement_scope\n";
        perf_summary << std::fixed << std::setprecision(6);
        std::ofstream perf_repetitions;
        if (benchmark) {
            perf_repetitions.open(output / "performance_repetitions.csv");
            if (!perf_repetitions) throw std::runtime_error("Cannot write repetition CSV");
            perf_repetitions << "repetition,extractor,matcher,processed_pairs,successful_pairs,failed_pairs,extract_first_ms,extract_second_ms,match_ms,essential_ms,pose_ms,scale_ms,accumulation_ms,total_algorithm_ms\n" << std::fixed << std::setprecision(6);
        }
        std::vector<std::array<double, 8>> samples;
        std::vector<std::vector<PairStats>> statistic_samples;
        std::vector<PairStats> pair_statistics;
        const char* stage_names[] = {"extract_first_ms", "extract_second_ms", "match_ms", "essential_ms", "pose_ms", "scale_ms", "accumulation_ms", "total_algorithm_ms"};
        std::map<std::string, PerformanceSummary> performance;
        struct Track { std::optional<vo::PoseAccumulator> accumulator; std::ofstream file; };
        std::map<std::string, Track> tracks;
        auto write_track = [](Track& track, std::size_t index, std::int64_t timestamp, const std::string& status, const std::string& reason) {
            auto& f = track.file;
            f << index << ',' << timestamp << ',' << status << ",\"";
            for (char ch : reason) { if (ch == '"') f << '"'; f << ch; }
            f << "\"," << std::setprecision(17);
            if (track.accumulator->valid()) {
                auto center = track.accumulator->camera_center();
                f << center.x() << ',' << center.y() << ',' << center.z();
                const auto& T = track.accumulator->world_to_camera();
                for (int i=0;i<3;++i) for (int j=0;j<4;++j) f << ',' << T(i,j);
            } else { for (int i=0;i<14;++i) f << ','; }
            f << '\n';
            if (!f) throw std::runtime_error("Cannot write trajectory");
        };
        for (const auto& config : configs) {
            std::string name=std::string(config.feature)+"_"+config.matcher;
            if (!selected.empty() && selected != name) continue;
            auto& track = tracks[name];
            if (!benchmark) track.file.open(output / (name + (individual ? "_individual_segments.csv" : "_trajectory.csv")));
            if (!benchmark && !track.file) throw std::runtime_error("Cannot open pose output: " + name);
            if (individual && !benchmark) {
                track.file << "start_frame_index,end_frame_index,start_timestamp,end_timestamp,extractor,matcher,"
                              "pose_status,segment_status,reason,gt_start_x,gt_start_y,gt_start_z,gt_end_x,gt_end_y,gt_end_z,"
                              "estimated_end_x,estimated_end_y,estimated_end_z,gt_scale,relative_rotation_error_degrees,"
                              "relative_translation_direction_error_degrees,gt_anchored_endpoint_error\n";
            } else if (!individual) {
                track.accumulator.emplace(first.ground_truth);
                if (!track.accumulator->valid()) throw std::runtime_error("Cannot initialize trajectory: " + name);
                if (!benchmark) {
                    track.file << "frame_index,timestamp,status,reason,center_x,center_y,center_z,r00,r01,r02,tx,r10,r11,r12,ty,r20,r21,r22,tz\n";
                    write_track(track, kapture::DatasetLoader::start_frame_index, first.timestamp, "initial", "");
                }
            }
            if (viewer) viewer->initial(name, first, individual);
        }
        const double initialization_ms = std::chrono::duration<double, std::milli>(Clock::now() - initialization_start).count();
        const auto initial_rng = cv::theRNG().state;
        bool errors = false;
        for (unsigned long pass = 0; pass < warmups + repetitions; ++pass) {
        const bool measured = pass >= warmups;
        const auto repetition = pass - (measured ? warmups : pass);
        if (pass) {
            first = dataset.load_frame(0);
            for (auto& entry : tracks) if (!individual) entry.second.accumulator.emplace(first.ground_truth);
        }
        if (benchmark) cv::theRNG().state = initial_rng;
        performance.clear();
        std::array<double, 8> totals{};
        pair_statistics.clear();
        // 인접 프레임은 원래 순서대로 처리합니다.
        for (std::size_t i = 0; i < pair_count; ++i) {
            auto second = dataset.load_frame(i + 1);
            const auto frame = kapture::DatasetLoader::start_frame_index + i + 1;
            for (const auto& config : configs) {
                const std::string name = std::string(config.feature) + "_" + config.matcher;
                if (!selected.empty() && selected != name) continue;
                summary << i << ',' << first.timestamp << ',' << second.timestamp << ',' << config.feature << ',' << config.matcher << ',';
                auto& track = tracks.at(name);
                bool trajectory_written = false;
                const char* pose_status = "not_run";
                vo::ScaledTranslation scaled;
                Performance perf;
                PairStats pair_stats;
                bool succeeded = false;
                Timer total{perf.total};
                try {
                    const auto f1 = timed(perf.extract1, [&] { return vo::extract_features(first.bgr, config.feature, kMaxFeatures, models); });
                    if (benchmark) { total.stop(); pair_stats.keypoints1 = f1.keypoints.size(); total.resume(); }
                    const auto f2 = timed(perf.extract2, [&] { return vo::extract_features(second.bgr, config.feature, kMaxFeatures, models); });
                    if (benchmark) { total.stop(); pair_stats.keypoints2 = f2.keypoints.size(); total.resume(); }
                    const auto matches = timed(perf.match, [&] { return std::string(config.matcher) == "LightGlue"
                        ? vo::match_lightglue(f1, f2, config.feature, models) : vo::match_bf(f1, f2, config.feature); });
                    if (benchmark) { total.stop(); pair_stats.before = matches.before_filtering; pair_stats.matches = matches.correspondences.size(); total.resume(); }
                    const auto essential = timed(perf.essential, [&] { return vo::estimate_essential(f1, f2, matches, first.calibration); });
                    if (benchmark) { total.stop(); pair_stats.ransac = essential.measured_inliers; pair_stats.essential_status = essential.success ? "ok" : "failed"; if (!essential.success) pair_stats.reason = essential.reason; total.resume(); }
                    const auto pose = timed(perf.pose, [&] { return vo::recover_relative_pose(f1, f2, matches, first.calibration, essential); });
                    if (benchmark) { total.stop(); pair_stats.cheirality = pose.measured_inliers; pair_stats.pose_status = pose.success ? "ok" : "failed"; if (!pose.success) pair_stats.reason = pose.reason; total.resume(); }
                    pose_status = pose.success ? "ok" : "failed";
                    scaled = timed(perf.scale, [&] { return vo::apply_ground_truth_scale(first.ground_truth, second.ground_truth, pose); });
                    const std::string stem = name + "_pair_" + std::to_string(i);
                    if (!benchmark) {
                        total.stop();
                        save_result(output / (stem + ".yml.gz"), first, second, f1, f2, matches, essential, pose, scaled);
                        cv::Mat visualization;
                        cv::drawMatches(first.bgr, f1.keypoints, second.bgr, f2.keypoints, matches.correspondences,
                                    visualization, kMatchLineThickness, cv::Scalar::all(-1), cv::Scalar::all(-1), {},
                                    cv::DrawMatchesFlags::NOT_DRAW_SINGLE_POINTS);
                        if (!cv::imwrite((output / (stem + ".jpg")).string(), visualization))
                            throw std::runtime_error("Cannot write match visualization");
                        total.resume();
                    }
                    // 독립 모드는 매 쌍의 정답 시작 포즈로 새 누적기를 만듭니다.
                    Timer accumulation{perf.accumulation};
                    std::optional<vo::PoseAccumulator> pair_accumulator;
                    if (individual) pair_accumulator.emplace(first.ground_truth);
                    auto& accumulator = individual ? *pair_accumulator : *track.accumulator;
                    const bool previously_valid = accumulator.valid();
                    const bool advanced = accumulator.advance(pose, scaled);
                    std::optional<kapture::Pose> estimate;
                    if (advanced) {
                        const auto& T = accumulator.world_to_camera();
                        estimate = kapture::Pose{T.block<3, 3>(0, 0), T.block<3, 1>(0, 3)};
                    }
                    accumulation.stop();
                    succeeded = pose.success && advanced;
                    total.stop();
                    if (benchmark && !advanced && pair_stats.reason.empty()) pair_stats.reason = accumulator.reason();
                    if (!benchmark && individual) {
                        std::optional<vo::RelativePoseErrors> pose_errors;
                        if (pose.success) pose_errors = vo::evaluate_relative_pose(first.ground_truth, second.ground_truth, pose);
                        write_individual_segment(track.file, config, frame, first, second, pose_status,
                                                 scaled, estimate, accumulator.reason(), pose_errors);
                    } else if (!benchmark) {
                        write_track(track, frame, second.timestamp,
                                    advanced ? "ok" : previously_valid ? "transition_failed" : "blocked",
                                    accumulator.reason());
                    }
                    trajectory_written = true;
                    if (viewer) viewer->pair(name, frame, first, second, f1, f2, matches, essential, pose,
                                scaled, estimate, accumulator.reason(), individual);
                    summary << "ok," << f1.keypoints.size() << ',' << f2.keypoints.size() << ',' << matches.before_filtering << ','
                            << matches.correspondences.size() << ',' << f1.extraction_ms << ',' << f2.extraction_ms << ',' << matches.matching_ms << ',' << (essential.success ? "ok" : "failed") << ',' << essential.inliers << ','
                            << (matches.correspondences.empty() ? 0.0 : double(essential.inliers) / matches.correspondences.size()) << ",\"";
                    for (char c : essential.reason) { if (c == '"') summary << '"'; summary << c; }
                    summary << "\"," << (pose.success ? "ok" : "failed") << ',' << pose.inliers << ',' << pose.median_parallax_degrees << ",\"";
                    for (char c : pose.reason) { if (c == '"') summary << '"'; summary << c; }
                    summary << "\"," << scaled.status << ',';
                    if (scaled.scale_valid) summary << std::setprecision(12) << scaled.gt_scale << std::setprecision(3);
                    summary << ",\"";
                    for (char c : scaled.reason) { if (c == '"') summary << '"'; summary << c; }
                    summary << "\",\n";
                    std::cout << stem << ": " << matches.correspondences.size() << " matches\n";
                } catch (const std::exception& e) {
                    // 한 조합의 실패를 기록하고 나머지 조합은 계속 실행합니다.
                    total.stop();
                    succeeded = false;
                    errors = true;
                    if (!trajectory_written && !benchmark) {
                        const std::string reason = std::string("processing error: ") + e.what();
                        if (individual) {
                            write_individual_segment(track.file, config, frame, first, second, pose_status,
                                                     scaled, std::nullopt, reason, std::nullopt);
                        } else {
                            const bool previously_valid = track.accumulator->valid();
                            track.accumulator->interrupt(reason);
                            write_track(track, frame, second.timestamp,
                                        previously_valid ? "transition_failed" : "blocked", track.accumulator->reason());
                        }
                    }
                    if (benchmark && !individual && !trajectory_written) track.accumulator->interrupt(std::string("processing error: ") + e.what());
                    if (viewer) viewer->failure(name, frame, second, e.what());
                    // 쉼표와 따옴표가 포함된 오류 메시지를 CSV 필드로 이스케이프합니다.
                    std::string reason = e.what();
                    if (benchmark) pair_stats.reason = reason;
                    std::string escaped;
                    for (char c : reason) { if (c == '"') escaped += '"'; escaped += c; }
                    summary << "error,,,,,,,,,,,,,,,,,,,\"" << escaped << "\"\n";
                    std::cerr << config.feature << " pair " << i << ": " << reason << '\n';
                }
                if (!measured) continue;
                auto& stats = performance[name];
                ++stats.pairs;
                stats.successful += succeeded;
                stats.total += perf.total;
                if (benchmark) {
                    const std::array<double, 8> values = {perf.extract1, perf.extract2, perf.match, perf.essential, perf.pose, perf.scale, perf.accumulation, perf.total};
                    for (std::size_t j = 0; j < totals.size(); ++j) totals[j] += values[j];
                    perf_pairs << repetition << ',';
                }
                perf_pairs << i << ',' << config.feature << ',' << config.matcher << ',' << (succeeded ? "ok" : "failed")
                           << ',' << perf.extract1 << ',' << perf.extract2 << ',' << perf.match << ',' << perf.essential
                           << ',' << perf.pose << ',' << perf.scale << ',' << perf.accumulation << ',' << perf.total;
                if (benchmark) {
                    auto field = [&](const auto& value) { perf_pairs << ','; if (value) perf_pairs << *value; };
                    field(pair_stats.keypoints1); field(pair_stats.keypoints2); field(pair_stats.before); field(pair_stats.matches);
                    field(pair_stats.ransac);
                    perf_pairs << ',';
                    if (pair_stats.ransac && pair_stats.matches && *pair_stats.matches) perf_pairs << double(*pair_stats.ransac) / *pair_stats.matches;
                    field(pair_stats.cheirality);
                    perf_pairs << ','; write_csv_text(perf_pairs, pair_stats.essential_status);
                    perf_pairs << ','; write_csv_text(perf_pairs, pair_stats.pose_status);
                    perf_pairs << ','; write_csv_text(perf_pairs, pair_stats.reason);
                    pair_statistics.push_back(std::move(pair_stats));
                }
                perf_pairs << '\n';
            }
            first = std::move(second);
        }
        if (!measured) continue;
        for (const auto& config : configs) {
            const std::string name = std::string(config.feature) + "_" + config.matcher;
            if (!selected.empty() && selected != name) continue;
            const auto& stats = performance.at(name);
            if (benchmark) {
                samples.push_back(totals);
                statistic_samples.push_back(pair_statistics);
                perf_repetitions << repetition << ',' << config.feature << ',' << config.matcher << ',' << stats.pairs << ',' << stats.successful << ',' << stats.pairs - stats.successful;
                for (double value : totals) perf_repetitions << ',' << value;
                perf_repetitions << '\n';
                continue;
            }
            perf_summary << config.feature << ',' << config.matcher << ',' << stats.pairs << ',' << stats.successful << ','
                         << stats.pairs - stats.successful << ',' << stats.total << ',' << stats.total / stats.pairs
                         << ",unavailable,unavailable,steady_clock,algorithm calls including model initialization; excluding image loading and output\n";
        }
        }
        if (benchmark) {
            const auto split = selected.find('_');
            const auto feature = selected.substr(0, split), matcher = selected.substr(split + 1);
            for (std::size_t j = 0; j < 8; ++j) {
                std::vector<double> values;
                double mean = 0;
                for (const auto& sample : samples) { values.push_back(sample[j]); mean += sample[j]; }
                mean /= values.size();
                std::sort(values.begin(), values.end());
                const auto n = values.size();
                const double median = n % 2 ? values[n / 2] : (values[n / 2 - 1] + values[n / 2]) / 2;
                double variance = 0;
                for (double value : values) variance += (value - mean) * (value - mean);
                perf_summary << feature << ',' << matcher << ',' << stage_names[j] << ',' << n << ',' << mean << ',' << median << ',' << values.front() << ',' << values.back() << ',' << std::sqrt(variance / n) << '\n';
            }
            std::ofstream stats_file(output / "benchmark_statistics.csv");
            stats_file << "extractor,matcher,repetition,processed_pairs,mean_keypoints_first,mean_keypoints_second,mean_matches_after,mean_ransac_inliers,mean_cheirality_inliers,successful_poses,failed_poses,not_run_poses\n" << std::fixed << std::setprecision(6);
            std::array<double, 9> across{};
            std::array<std::size_t, 9> available{};
            for (std::size_t rep = 0; rep < statistic_samples.size(); ++rep) {
                const auto& pairs = statistic_samples[rep];
                std::array<double, 5> sums{};
                std::array<std::size_t, 5> counts{};
                std::size_t success = 0, failed = 0;
                for (const auto& p : pairs) {
                    const std::array<std::optional<double>, 5> values = {p.keypoints1, p.keypoints2, p.matches, p.ransac, p.cheirality};
                    for (std::size_t j = 0; j < values.size(); ++j) if (values[j]) { sums[j] += *values[j]; ++counts[j]; }
                    success += p.pose_status == "ok"; failed += p.pose_status == "failed";
                }
                stats_file << feature << ',' << matcher << ',' << rep << ',' << pairs.size();
                across[0] += pairs.size(); ++available[0];
                for (std::size_t j = 0; j < sums.size(); ++j) {
                    stats_file << ',';
                    if (counts[j]) { const double mean = sums[j] / counts[j]; stats_file << mean; across[j + 1] += mean; ++available[j + 1]; }
                }
                const std::array<std::size_t, 3> pose_counts = {success, failed, pairs.size() - success - failed};
                for (std::size_t j = 0; j < pose_counts.size(); ++j) { stats_file << ',' << pose_counts[j]; across[j + 6] += pose_counts[j]; ++available[j + 6]; }
                stats_file << '\n';
            }
            stats_file << feature << ',' << matcher << ",mean";
            for (std::size_t j = 0; j < across.size(); ++j) { stats_file << ','; if (available[j]) stats_file << across[j] / available[j]; }
            stats_file << '\n';
            stats_file.flush();
            if (!stats_file) throw std::runtime_error("Failed writing benchmark statistics");
            std::ofstream init(output / "initialization.csv");
            init << "extractor,matcher,initialization_ms,warmup_passes,repetitions,configured_feature_limit,extractor_model\n" << std::setprecision(9) << feature << ',' << matcher << ',' << initialization_ms << ',' << warmups << ',' << repetitions << ',';
            if (feature != "ALIKED") init << kMaxFeatures;
            init << ',';
            if (feature == "ALIKED") init << "aliked-n16rot-top1k-640.onnx";
            else if (feature == "DISK") init << "disk.onnx";
            init << '\n';
            init.close();
            perf_repetitions.flush();
            if (!init || !perf_repetitions) throw std::runtime_error("Failed writing benchmark CSV files");
        }
        perf_pairs.flush(); perf_summary.flush();
        if (!perf_pairs || !perf_summary) throw std::runtime_error("Failed writing performance CSV files");
        summary.flush();
        if (!summary) throw std::runtime_error("Failed writing summary.csv");
        return errors ? 1 : 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        return 1;
    }
}

// Keywords:
// Korean: 시각 오도메트리, 벤치마크, 명령행
// English: Visual Odometry, Benchmark, CLI, Rerun
// ============================================================================

#endif

