// 현재 OpenCV에서 ALIKED, DISK, LightGlue의 팩토리 함수를 컴파일하고 링크할 수 있는지 확인합니다.

#include <opencv2/features.hpp>
#include <opencv2/dnn.hpp>
#include <iostream>
// 세 클래스의 팩토리 함수 선언과 링크 가능 여부를 확인합니다.
int main() {
    // 함수 주소를 사용해 선언과 링커 심볼을 모두 확인합니다.
    auto volatile a = static_cast<cv::Ptr<cv::ALIKED>(*)(const cv::String&, const cv::ALIKED::Params&)>(&cv::ALIKED::create);
    auto volatile d = static_cast<cv::Ptr<cv::DISK>(*)(const cv::String&, int, float, const cv::Size&, int, int)>(&cv::DISK::create);
    auto volatile l = static_cast<cv::Ptr<cv::LightGlueMatcher>(*)(const cv::String&, float, int, int, int)>(&cv::LightGlueMatcher::create);
    std::cout << CV_VERSION << ": ALIKED=" << bool(a) << " DISK=" << bool(d) << " LightGlue=" << bool(l) << '\n';
}
