// 프레임별 매칭과 포즈 추정 결과를 Rerun 뷰어 또는 기록 파일로 보내는 클래스를 선언합니다.

#pragma once
#include "pose_accumulator.hpp"
#include <rerun.hpp>
#include <map>
#include <optional>
namespace vo {
// 이미지 매칭, 카메라 포즈와 궤적을 Rerun 기록 또는 뷰어에 표시합니다.
class RerunVisualizer {
public:
    RerunVisualizer(const std::string& output, const std::string& blueprint);
    void initial(const std::string& name, const kapture::Frame&, bool individual);
    void pair(const std::string& name, std::size_t frame, const kapture::Frame&, const kapture::Frame&,
              const Features&, const Features&, const Matches&, const EssentialResult&, const RelativePose&,
              const ScaledTranslation&, const std::optional<kapture::Pose>& estimate,
              const std::string& reason, bool individual);
    void failure(const std::string& name, std::size_t frame, const kapture::Frame&, const std::string& reason);
private:
    rerun::RecordingStream rec_{"essential_matrix_vo"};
    std::map<std::string,std::vector<rerun::encodings::Vec3D>> paths_;
    void camera(const std::string& path, const kapture::Pose&, rerun::Color color);
    void trajectory(const std::string& path, const Eigen::Vector3d&, rerun::Color color);
};
}
