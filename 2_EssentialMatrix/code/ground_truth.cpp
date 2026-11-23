// 정답 카메라 중심 사이의 거리를 구해 단안 영상에서 추정한 단위 이동 벡터에 곱합니다.

#include "ground_truth.hpp"
#include <cmath>
namespace vo {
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
}
