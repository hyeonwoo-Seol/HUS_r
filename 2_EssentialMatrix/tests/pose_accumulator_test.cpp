#include "pose_accumulator.hpp"
#include <cmath>
#include <iostream>
int main() {
    const Eigen::Matrix3d R=Eigen::AngleAxisd(0.6,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    kapture::Pose initial{R,Eigen::Vector3d(2,-1,3)};
    vo::PoseAccumulator acc(initial);
    if (!acc.valid() || (acc.camera_center()-initial.camera_center()).norm()>1e-9) return 1;
    vo::RelativePose rel; rel.success=true;
    const Eigen::Matrix3d rot=Eigen::AngleAxisd(0.4,Eigen::Vector3d::UnitY()).toRotationMatrix();
    rel.rotation=cv::Mat(3,3,CV_64F);
    for(int i=0;i<3;i++) for(int j=0;j<3;j++) rel.rotation.at<double>(i,j)=rot(i,j);
    vo::ScaledTranslation scale; scale.status="ok"; double tr[]={0.1,0.2,0.3}; scale.translation=cv::Mat(3,1,CV_64F,tr).clone();
    if (!acc.advance(rel,scale)) return 2;
    Eigen::Matrix4d a=Eigen::Matrix4d::Identity(), b=a;
    a.block<3,3>(0,0)=R; a.block<3,1>(0,3)=initial.t_cw;
    b.block<3,3>(0,0)=rot; b.block<3,1>(0,3)=Eigen::Vector3d(0.1,0.2,0.3);
    Eigen::Matrix4d expected=b*a;
    if (!acc.world_to_camera().isApprox(expected,1e-10) || !acc.camera_center().isApprox(-expected.block<3,3>(0,0).transpose()*expected.block<3,1>(0,3),1e-10)) return 3;
    scale.status="pose_unavailable"; scale.reason="no pose";
    if (acc.advance(rel,scale) || acc.valid()) return 4;
    scale.status="ok";
    if (acc.advance(rel,scale) || acc.valid() || acc.reason().find("no pose")==std::string::npos) return 5;
    std::cout << "Composition, inverse, and failure propagation: passed\n";
}
