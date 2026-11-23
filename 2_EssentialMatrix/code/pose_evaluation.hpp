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

}  // namespace vo
