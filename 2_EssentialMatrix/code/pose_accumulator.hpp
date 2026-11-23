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
