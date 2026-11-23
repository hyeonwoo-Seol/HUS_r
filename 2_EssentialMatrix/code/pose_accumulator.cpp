// 초기 카메라 포즈에 프레임 간 상대 변환을 순서대로 합성하고, 전이가 실패하면 누적을 중단합니다.

#include "pose_accumulator.hpp"
#include <cmath>
namespace vo {
PoseAccumulator::PoseAccumulator(const kapture::Pose& initial) {
    if (!initial.R_cw.allFinite() || !initial.t_cw.allFinite() ||
        !(initial.R_cw.transpose()*initial.R_cw).isApprox(Eigen::Matrix3d::Identity(),1e-6) || std::abs(initial.R_cw.determinant()-1)>1e-6) {
        interrupt("invalid initial ground truth pose"); return;
    }
    T_cw_.block<3,3>(0,0)=initial.R_cw;
    T_cw_.block<3,1>(0,3)=initial.t_cw;
}
// 최초 실패 원인을 보존해 이후 프레임에서도 중단 상태를 유지합니다.
void PoseAccumulator::interrupt(const std::string& reason) { if (valid_) { valid_=false; reason_=reason; } }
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
}
