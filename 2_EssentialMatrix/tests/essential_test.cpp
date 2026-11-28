#include "essential_estimator.hpp"
#include "pose_recovery.hpp"
#include <cmath>
#include <iostream>
int main() {
    kapture::Calibration c{640,480,500,510,320,240,0,0,0,0};
    vo::Features a,b; vo::Matches matches;
    for (int i=0;i<40;++i) {
        double x=(i%8-3.5)*0.3, y=(i/8-2)*0.25, z=3.0+(i%7)*0.2;
        a.keypoints.emplace_back(cv::Point2f(float(c.fx*x/z+c.cx),float(c.fy*y/z+c.cy)),1);
        b.keypoints.emplace_back(cv::Point2f(float(c.fx*(x+0.3)/z+c.cx),float(c.fy*y/z+c.cy)),1);
        matches.correspondences.emplace_back(i,i,0.f);
    }
    auto result=vo::estimate_essential(a,b,matches,c);
    if (!result.success || result.inliers<35 || result.inlier_mask.total()!=40 || std::abs(result.normalized_threshold-1.0/505)>1e-12) return 1;
    auto pose=vo::recover_relative_pose(a,b,matches,c,result);
    if (!pose.success || pose.inliers<35 || pose.cheirality_mask.total()!=40 || cv::norm(pose.rotation-cv::Mat::eye(3,3,CV_64F))>0.01 || pose.translation.at<double>(0)<0.99) return 3;
    auto weak=vo::recover_relative_pose(a,b,matches,c,result,30.0);
    if (weak.success || weak.reason!="insufficient parallax" || !weak.rotation.empty() || !weak.measured_inliers || *weak.measured_inliers != pose.inliers) return 4;
    matches.correspondences.resize(7);
    result=vo::estimate_essential(a,b,matches,c);
    if (result.success || result.reason.empty() || !result.inlier_mask.empty() || result.measured_inliers) return 2;
    auto failed_pose=vo::recover_relative_pose(a,b,matches,c,result);
    if (failed_pose.success || !failed_pose.translation.empty() || failed_pose.measured_inliers) return 5;
    std::cout << "Synthetic geometry and insufficient matches: passed\n";
}
