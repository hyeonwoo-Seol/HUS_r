// 특징점, 디스크립터, 매칭 결과의 자료형과 특징 추출 및 매칭 함수를 선언합니다.

#pragma once

#include <opencv2/features.hpp>
#include <string>
#include <vector>

namespace vo {
// 특징점과 그 순서에 대응하는 디스크립터를 저장합니다.
struct Features {
    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descriptors;
    double extraction_ms = 0;
    // 학습 기반 매칭에는 패딩된 모델 입력 좌표를 별도로 사용합니다.
    std::vector<cv::KeyPoint> matcher_keypoints;
    cv::Size matcher_image_size;
};
// 매칭 인덱스는 각각 첫 번째와 두 번째 이미지의 특징점을 가리킵니다.
struct Matches {
    std::vector<cv::DMatch> correspondences;
    std::size_t before_filtering = 0;
    double matching_ms = 0;
};
// 지원하는 검출기로 특징을 추출하고 BF 또는 LightGlue로 대응점을 찾습니다.
Features extract_features(const cv::Mat& bgr, const std::string& method, int max_features = 2000, const std::string& models = "");
Matches match_bf(const Features& first, const Features& second, const std::string& method, float ratio = 0.75f);
Matches match_lightglue(const Features& first, const Features& second, const std::string& method, const std::string& models);
}
