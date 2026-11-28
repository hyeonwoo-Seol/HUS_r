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
