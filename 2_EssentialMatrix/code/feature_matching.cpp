// SIFT, ORB, ALIKED, DISK로 영상의 특징을 추출하고 BF 또는 LightGlue로 두 영상의 대응점을 찾습니다.

#include "feature_matching.hpp"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <filesystem>
#include <stdexcept>

namespace vo {
using Clock = std::chrono::steady_clock;
static double elapsed(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}
// 방법에 맞는 검출기를 생성하고 특징점과 디스크립터를 추출합니다.
Features extract_features(const cv::Mat& bgr, const std::string& method, int max_features, const std::string& models) {
    if (bgr.empty() || max_features <= 0) throw std::invalid_argument("Invalid image or feature limit");
    cv::Ptr<cv::Feature2D> extractor;
    if (method == "SIFT") extractor = cv::SIFT::create(max_features);
    else if (method == "ORB") extractor = cv::ORB::create(max_features);
    else if (method == "ALIKED") extractor = cv::ALIKED::create((std::filesystem::path(models) / "aliked-n16rot-top1k-640.onnx").string());
    else if (method == "DISK") extractor = cv::DISK::create((std::filesystem::path(models) / "disk.onnx").string(), max_features, 0.f, cv::Size(640, 640));
    else throw std::invalid_argument("Unsupported feature extractor: " + method);
    cv::Mat gray;
    const bool learned = method == "ALIKED" || method == "DISK";
    double scale = 1; int left = 0, top = 0;
    // 학습 모델 입력에 맞춰 비율을 유지한 채 정사각형으로 패딩합니다.
    if (learned) {
        scale = std::min(640.0 / bgr.cols, 640.0 / bgr.rows);
        cv::Mat resized;
        cv::resize(bgr, resized, cv::Size(cvRound(bgr.cols * scale), cvRound(bgr.rows * scale)));
        left = (640 - resized.cols) / 2; top = (640 - resized.rows) / 2;
        cv::copyMakeBorder(resized, gray, top, 640 - resized.rows - top, left, 640 - resized.cols - left, cv::BORDER_CONSTANT);
    } else cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    Features result;
    const auto start = Clock::now();
    extractor->detectAndCompute(gray, cv::noArray(), result.keypoints, result.descriptors);
    result.extraction_ms = elapsed(start);
    // 패딩 영역의 점을 제거하고 이미지 원본 좌표로 되돌립니다.
    if (learned) {
        Features filtered;
        filtered.extraction_ms = result.extraction_ms;
        filtered.matcher_image_size = gray.size();
        for (int i = 0; i < static_cast<int>(result.keypoints.size()); ++i) {
            auto kp = result.keypoints[i];
            const auto net_kp = kp;
            // 크기 조정 시 정수 반올림을 고려해 각 축을 독립적으로 복원합니다.
            const int rw = cvRound(bgr.cols * scale), rh = cvRound(bgr.rows * scale);
            kp.pt.x = (kp.pt.x - left) * bgr.cols / rw;
            kp.pt.y = (kp.pt.y - top) * bgr.rows / rh;
            if (kp.pt.x < 0 || kp.pt.y < 0 || kp.pt.x >= bgr.cols || kp.pt.y >= bgr.rows) continue;
            filtered.keypoints.push_back(kp);
            filtered.matcher_keypoints.push_back(net_kp);
            filtered.descriptors.push_back(result.descriptors.row(i));
        }
        result = std::move(filtered);
    }
    if (!result.descriptors.empty() && result.descriptors.rows != static_cast<int>(result.keypoints.size()))
        throw std::runtime_error("Descriptor and keypoint counts differ");
    if (!result.descriptors.empty() && !cv::checkRange(result.descriptors))
        throw std::runtime_error("Non-finite descriptors");
    if (learned && !result.descriptors.empty() && (result.descriptors.type() != CV_32F || result.descriptors.cols != 128))
        throw std::runtime_error("Learned model must return float32 128-dimensional descriptors");
    for (const auto& kp : result.keypoints)
        if (!std::isfinite(kp.pt.x) || !std::isfinite(kp.pt.y)) throw std::runtime_error("Non-finite keypoint");
    return result;
}
// 최근접 후보 두 개에 비율 검사를 적용하고 중복 대응을 제거합니다.
Matches match_bf(const Features& first, const Features& second, const std::string& method, float ratio) {
    if (!(ratio > 0 && ratio < 1)) throw std::invalid_argument("Ratio must be between 0 and 1");
    const int norm = method == "ORB" ? cv::NORM_HAMMING : (method == "SIFT" || method == "ALIKED" || method == "DISK") ? cv::NORM_L2 : -1;
    if (norm < 0) throw std::invalid_argument("Unsupported BF descriptor type: " + method);
    Matches result;
    if (first.descriptors.empty() || second.descriptors.rows < 2) return result;
    const int expected_type = method == "ORB" ? CV_8U : CV_32F;
    if (first.descriptors.type() != expected_type || second.descriptors.type() != expected_type ||
        first.descriptors.cols != second.descriptors.cols ||
        first.descriptors.rows != static_cast<int>(first.keypoints.size()) ||
        second.descriptors.rows != static_cast<int>(second.keypoints.size()))
        throw std::invalid_argument("Invalid descriptor type, dimensions, or keypoint count");
    const auto start = Clock::now();
    std::vector<std::vector<cv::DMatch>> nearest;
    cv::BFMatcher(norm).knnMatch(first.descriptors, second.descriptors, nearest, 2);
    std::vector<cv::DMatch> candidates;
    for (const auto& pair : nearest) {
        if (pair.empty()) continue;
        ++result.before_filtering;
        if (pair.size() < 2) continue;
        const auto& m = pair[0];
        if (m.queryIdx < 0 || m.queryIdx >= first.descriptors.rows || m.trainIdx < 0 ||
            m.trainIdx >= second.descriptors.rows || !std::isfinite(m.distance) ||
            !std::isfinite(pair[1].distance) || !(m.distance < ratio * pair[1].distance)) continue;
        candidates.push_back(m);
    }
    // 두 번째 이미지의 특징점은 한 번만 사용하며 디스크립터 거리가 작은 매칭을 우선합니다.
    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) { return a.distance < b.distance; });
    std::set<int> used_train;
    for (const auto& m : candidates) if (used_train.insert(m.trainIdx).second) result.correspondences.push_back(m);
    result.matching_ms = elapsed(start);
    return result;
}

// 모델 종류에 맞는 좌표 정규화와 신뢰도 기준으로 학습 기반 매칭을 수행합니다.
Matches match_lightglue(const Features& first, const Features& second, const std::string& method, const std::string& models) {
    if (method != "ALIKED" && method != "DISK") throw std::invalid_argument("Incompatible LightGlue feature type");
    auto matcher = cv::LightGlueMatcher::create((std::filesystem::path(models) / (method == "ALIKED" ? "aliked_lightglue.onnx" : "disk_lightglue.onnx")).string(), 0.2f, 0, 0, method == "ALIKED" ? cv::LG_ALIKED : cv::LG_DISK);
    Matches result;
    if (first.descriptors.empty() || second.descriptors.empty()) return result;
    matcher->setImagePairInfo(first.matcher_keypoints, second.matcher_keypoints, first.matcher_image_size, second.matcher_image_size);
    const auto start = Clock::now();
    matcher->match(first.descriptors, second.descriptors, result.correspondences);
    result.matching_ms = elapsed(start);
    result.before_filtering = result.correspondences.size(); // API에서 이미 신뢰도 필터링을 적용했습니다.
    for (const auto& m : result.correspondences)
        if (m.queryIdx < 0 || m.trainIdx < 0 || m.queryIdx >= first.descriptors.rows || m.trainIdx >= second.descriptors.rows || !std::isfinite(m.distance))
            throw std::runtime_error("Invalid LightGlue correspondence");
    return result;
}
}
