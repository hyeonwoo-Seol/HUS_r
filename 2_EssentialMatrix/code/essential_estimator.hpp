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
