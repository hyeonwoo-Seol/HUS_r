#include "ground_truth.hpp"
#include <cmath>
#include <iostream>
int main() {
    const Eigen::Matrix3d r = Eigen::AngleAxisd(1.1, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d c1(2,3,1), c2(5,7,1);
    kapture::Pose first{r, -r*c1};
    kapture::Pose second{Eigen::Matrix3d::Identity(), -c2};
    vo::RelativePose pose; pose.success=true;
    double dir[]={0.0, 0.6, 0.8}; pose.translation=cv::Mat(3,1,CV_64F,dir).clone();
    const auto scaled=vo::apply_ground_truth_scale(first,second,pose);
    if (scaled.status!="ok" || std::abs(scaled.gt_scale-5)>1e-9 || std::abs(scaled.translation.at<double>(1)-3)>1e-9 || std::abs(scaled.translation.at<double>(2)-4)>1e-9) return 1;
    const auto stationary=vo::apply_ground_truth_scale(first,first,pose);
    if (stationary.status!="stationary" || !stationary.scale_valid || !stationary.translation.empty()) return 2;
    pose.success=false; pose.reason="test";
    const auto failed=vo::apply_ground_truth_scale(first,second,pose);
    if (failed.status!="pose_unavailable" || !failed.scale_valid || std::abs(failed.gt_scale-5)>1e-9 || !failed.translation.empty()) return 3;
    pose.success=true; pose.translation.at<double>(1)=5;
    if (vo::apply_ground_truth_scale(first,second,pose).status!="invalid_input") return 4;
    std::cout << "GT camera centers, scale, direction and failure states: passed\n";
}
