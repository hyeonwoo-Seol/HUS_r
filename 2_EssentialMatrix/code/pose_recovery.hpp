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
