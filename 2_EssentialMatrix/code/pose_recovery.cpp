// 본질 행렬에서 상대 회전과 단위 이동 방향을 복원하고, 삼각측량한 점의 깊이와 관측 시차를 검사합니다.

#include "pose_recovery.hpp"
#include <opencv2/geometry.hpp>
#include <algorithm>
#include <cmath>

namespace vo {
RelativePose recover_relative_pose(const Features& a, const Features& b, const Matches& matches,
                                   const kapture::Calibration& c, const EssentialResult& e, double min_parallax) {
    RelativePose result;
    auto fail = [&](const std::string& reason) { result.reason=reason; result.rotation.release(); result.translation.release(); result.cheirality_mask.release(); result.inliers=0; return result; };
    if (!e.success) return fail("essential matrix unavailable: " + e.reason);
    if (e.matrix.rows != 3 || e.matrix.cols != 3 || !cv::checkRange(e.matrix) || e.inlier_mask.type()!=CV_8U || e.inlier_mask.total()!=matches.correspondences.size()) return fail("invalid essential matrix or mask");
    if (!std::isfinite(min_parallax) || min_parallax < 0 || !std::isfinite(c.fx) || !std::isfinite(c.fy) || c.fx<=0 || c.fy<=0) return fail("invalid calibration or parallax threshold");
    std::vector<cv::Point2d> p1,p2,n1,n2;
    for (const auto& m : matches.correspondences) {
        if (m.queryIdx<0 || m.trainIdx<0 || m.queryIdx>=static_cast<int>(a.keypoints.size()) || m.trainIdx>=static_cast<int>(b.keypoints.size())) return fail("invalid match index");
        const auto x=a.keypoints[m.queryIdx].pt, y=b.keypoints[m.trainIdx].pt;
        if (!std::isfinite(x.x) || !std::isfinite(x.y) || !std::isfinite(y.x) || !std::isfinite(y.y)) return fail("non-finite keypoint");
        p1.emplace_back(x.x,x.y); p2.emplace_back(y.x,y.y);
    }
    try {
        double kd[]={c.fx,0,c.cx,0,c.fy,c.cy,0,0,1}, dd[]={c.k1,c.k2,c.p1,c.p2};
        cv::Mat K(3,3,CV_64F,kd), dist(1,4,CV_64F,dd);
        cv::undistortPoints(p1,n1,K,dist); cv::undistortPoints(p2,n2,K,dist);
        result.cheirality_mask=e.inlier_mask.clone(); // RANSAC 마스크를 보존하면서 전방 점 검사 결과를 받습니다.
        result.inliers=cv::recoverPose(e.matrix,n1,n2,result.rotation,result.translation,1.0,cv::Point2d(0,0),result.cheirality_mask);
        result.measured_inliers = result.inliers;
        if (result.inliers<8) return fail("fewer than 8 cheirality inliers");
        if (result.inliers < cv::countNonZero(e.inlier_mask)*0.5) return fail("fewer than half of RANSAC inliers pass cheirality");
        if (result.rotation.rows!=3 || result.rotation.cols!=3 || result.translation.total()!=3 || !cv::checkRange(result.rotation) || !cv::checkRange(result.translation)) return fail("invalid pose output");
        cv::Mat R; result.rotation.convertTo(R,CV_64F); cv::Mat t; result.translation.convertTo(t,CV_64F);
        cv::Mat orthogonality=R.t()*R-cv::Mat::eye(3,3,CV_64F);
        const double tn=cv::norm(t);
        if (cv::norm(orthogonality)>1e-6 || std::abs(cv::determinant(R)-1)>1e-6) return fail("invalid rotation matrix");
        if (!std::isfinite(tn) || std::abs(tn-1)>1e-6) return fail("translation direction is not unit length");
        // 두 관측 광선을 같은 좌표계에서 비교해 회전을 제거한 시차를 구합니다.
        std::vector<double> angles;
        for (size_t i=0;i<n1.size();++i) {
            if (!result.cheirality_mask.at<uchar>(static_cast<int>(i))) continue;
            cv::Vec3d r1(n1[i].x,n1[i].y,1), r2(n2[i].x,n2[i].y,1);
            cv::Mat ray2=(cv::Mat_<double>(3,1));
            ray2.at<double>(0)=r2[0]; ray2.at<double>(1)=r2[1]; ray2.at<double>(2)=1;
            cv::Mat rotated=R.t()*ray2;
            cv::Vec3d q(rotated.at<double>(0),rotated.at<double>(1),rotated.at<double>(2));
            const double cosine=std::clamp(r1.dot(q)/(cv::norm(r1)*cv::norm(q)),-1.0,1.0);
            angles.push_back(std::acos(cosine)*180.0/CV_PI);
        }
        if (angles.size()!=static_cast<size_t>(result.inliers)) return fail("invalid cheirality mask");
        // 시차의 중앙값이 너무 작으면 이동 방향이 불안정하므로 실패로 처리합니다.
        const auto middle=angles.begin()+angles.size()/2; std::nth_element(angles.begin(),middle,angles.end());
        result.median_parallax_degrees=*middle;
        if (!std::isfinite(result.median_parallax_degrees) || result.median_parallax_degrees<min_parallax) return fail("insufficient parallax");
        result.rotation=R; result.translation=t; result.success=true; return result;
    } catch (const cv::Exception& ex) { return fail(ex.what()); }
}
}
