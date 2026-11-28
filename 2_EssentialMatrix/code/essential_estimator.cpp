// 렌즈 왜곡을 보정한 특징점 대응으로 본질 행렬을 추정하고 RANSAC에서 채택한 대응점을 표시하는 마스크를 반환합니다.

#include "essential_estimator.hpp"
#include <opencv2/geometry.hpp>
#include <cmath>
namespace vo {
EssentialResult estimate_essential(const Features& first, const Features& second, const Matches& matches,
                                   const kapture::Calibration& c, double pixels, double confidence) {
    EssentialResult out;
    auto fail = [&](const std::string& message) { out.reason = message; out.matrix.release(); out.inlier_mask.release(); out.inliers = 0; return out; };
    if (!std::isfinite(c.fx) || !std::isfinite(c.fy) || c.fx <= 0 || c.fy <= 0 ||
        !std::isfinite(pixels) || pixels <= 0 || !(confidence > 0 && confidence < 1)) return fail("invalid calibration or RANSAC settings");
    // 최소 다섯 점으로 여러 해가 나오는 경우를 피하고 충분한 입력을 요구합니다.
    if (matches.correspondences.size() < 8) return fail("fewer than 8 correspondences");
    std::vector<cv::Point2d> p1, p2;
    for (const auto& m : matches.correspondences) {
        if (m.queryIdx < 0 || m.trainIdx < 0 || m.queryIdx >= static_cast<int>(first.keypoints.size()) || m.trainIdx >= static_cast<int>(second.keypoints.size())) return fail("invalid match index");
        const auto a = first.keypoints[m.queryIdx].pt, b = second.keypoints[m.trainIdx].pt;
        if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x) || !std::isfinite(b.y)) return fail("non-finite keypoint");
        p1.emplace_back(a.x,a.y); p2.emplace_back(b.x,b.y);
    }
    try {
        double kdata[] = {c.fx,0,c.cx, 0,c.fy,c.cy, 0,0,1};
        const cv::Mat K(3,3,CV_64F,kdata);
        double ddata[] = {c.k1,c.k2,c.p1,c.p2};
        const cv::Mat distortion(1,4,CV_64F,ddata);
        std::vector<cv::Point2d> n1,n2;
        // 렌즈 왜곡을 제거하고 카메라 내부 파라미터로 정규화합니다.
        cv::undistortPoints(p1,n1,K,distortion);
        cv::undistortPoints(p2,n2,K,distortion);
        for (size_t i=0;i<n1.size();++i)
            if (!std::isfinite(n1[i].x) || !std::isfinite(n1[i].y) || !std::isfinite(n2[i].x) || !std::isfinite(n2[i].y)) return fail("non-finite undistorted coordinates");
        // 픽셀 기준 1픽셀을 평균 초점거리로 나누어 정규 좌표 단위로 변환합니다.
        out.normalized_threshold = pixels / ((c.fx+c.fy)*0.5);
        // 같은 입력에서 RANSAC 결과를 재현할 수 있도록 난수 시드를 고정합니다.
        cv::setRNGSeed(42);
        out.matrix = cv::findEssentialMat(n1,n2,1.0,cv::Point2d(0,0),cv::RANSAC,confidence,out.normalized_threshold,1000,out.inlier_mask);
        if (out.matrix.rows != 3 || out.matrix.cols != 3 || !cv::checkRange(out.matrix) || cv::norm(out.matrix) < 1e-12) return fail("essential matrix estimation failed");
        if (out.inlier_mask.total() != matches.correspondences.size() || out.inlier_mask.type() != CV_8U) return fail("invalid RANSAC mask");
        out.inliers = cv::countNonZero(out.inlier_mask);
        out.measured_inliers = out.inliers;
        if (out.inliers < 5) return fail("fewer than 5 RANSAC inliers");
        out.success = true;
        return out;
    } catch (const cv::Exception& e) { return fail(e.what()); }
}
}
