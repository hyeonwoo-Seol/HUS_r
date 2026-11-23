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
