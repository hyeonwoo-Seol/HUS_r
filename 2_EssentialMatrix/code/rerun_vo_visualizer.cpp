// 특징점 매칭, 정답·추정 카메라 포즈와 궤적, 평가 지표를 Rerun에 기록합니다.

#include "rerun_vo_visualizer.hpp"
#include "pose_evaluation.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <iomanip>
#include <sstream>
namespace vo {
namespace {
rerun::encodings::Vec3D vec(const Eigen::Vector3d& p) { return {float(p.x()),float(p.y()),float(p.z())}; }
const rerun::Color gt_color(0,220,180), est_color(255,110,30);
void image(const rerun::RecordingStream& rec,const std::string& path,const cv::Mat& bgr) {
    std::vector<unsigned char> bytes;
    if (!cv::imencode(".jpg",bgr,bytes)) throw std::runtime_error("Cannot encode Rerun image");
    rec.log(path,rerun::EncodedImage::from_bytes(std::move(bytes),"image/jpeg"));
}
}
// 출력 인자에 따라 라이브 뷰어를 열거나 기록 파일을 저장합니다.
RerunVisualizer::RerunVisualizer(const std::string& output,const std::string& blueprint) {
    if (output=="--viewer") rec_.spawn().throw_on_failure();
    else rec_.save(output).throw_on_failure();
    rec_.try_log_file_from_path(blueprint).throw_on_failure();
}
void RerunVisualizer::trajectory(const std::string& path,const Eigen::Vector3d& center,rerun::Color color) {
    auto& points=paths_[path]; points.push_back(vec(center));
    rec_.log(path,rerun::LineStrips3D({rerun::components::LineStrip3D(points)}).with_colors({color}).with_radii({0.01f}));
    std::vector<rerun::Position3D> positions;
    for (auto p:points) positions.emplace_back(p);
    rec_.log(path+"/positions",rerun::Points3D(positions).with_colors({color}).with_radii({0.025f}));
}
void RerunVisualizer::camera(const std::string& path,const kapture::Pose& pose,rerun::Color color) {
    // 월드→카메라 회전의 전치로 카메라 축을 월드 좌표계에 표시합니다.
    const Eigen::Vector3d center=pose.camera_center(); const Eigen::Matrix3d orientation=pose.R_cw.transpose();
    rec_.log(path+"/highlight",rerun::Points3D({rerun::Position3D(vec(center))}).with_colors({color}).with_radii({0.07f}));
    std::vector<rerun::Position3D> origins(3,rerun::Position3D(vec(center)));
    std::vector<rerun::Vector3D> axes;
    for(int i=0;i<3;++i) axes.emplace_back(vec(orientation.col(i)*0.3));
    rec_.log(path+"/axes",rerun::Arrows3D::from_vectors(axes).with_origins(origins).with_colors({rerun::Color(255,0,0),rerun::Color(0,255,0),rerun::Color(0,100,255)}).with_radii({0.01f}));
}
void RerunVisualizer::initial(const std::string& name, const kapture::Frame& f, bool individual) {
    const auto frame = kapture::DatasetLoader::start_frame_index;
    rec_.set_time_sequence("frame_index", frame);
    const std::string root="vo/"+name;
    camera(root+"/world/gt/current",f.ground_truth,gt_color);
    trajectory(root+"/world/gt/trajectory",f.ground_truth.camera_center(),gt_color);
    if (!individual) {
        camera(root+"/world/estimated/current",f.ground_truth,est_color);
        trajectory(root+"/world/estimated/trajectory",f.ground_truth.camera_center(),est_color);
    }
    std::ostringstream info;
    info << "Mode: " << (individual ? "individual" : "accumulated")
         << "\nCamera: " << kapture::DatasetLoader::camera_id
         << "\nInitial GT frame: " << frame << ". Select frame " << frame + 1 << " or later for a pair.";
    rec_.log(root+"/info",rerun::TextDocument(info.str()));
    rec_.log(root+"/matches",rerun::Clear(true));
}
void RerunVisualizer::pair(const std::string& name,std::size_t frame,const kapture::Frame& a,const kapture::Frame& b,
 const Features& f1,const Features& f2,const Matches& m,const EssentialResult& e,const RelativePose& pose,
 const ScaledTranslation& scale, const std::optional<kapture::Pose>& estimate,
 const std::string& reason, bool individual) {
    rec_.set_time_sequence("frame_index",frame);
    const std::string root="vo/"+name;
    // 원본 비율을 유지한 두 이미지를 붙이고 RANSAC 판정에 따라 선 색상을 구분합니다.
    cv::Mat canvas; cv::hconcat(a.bgr,b.bgr,canvas);
    for(size_t i=0;i<m.correspondences.size();++i) {
        const auto& match=m.correspondences[i]; const auto x=f1.keypoints.at(match.queryIdx).pt;
        auto y=f2.keypoints.at(match.trainIdx).pt; y.x+=a.bgr.cols;
        const cv::Scalar color=!e.success?cv::Scalar(0,220,255):e.inlier_mask.at<uchar>(int(i))?cv::Scalar(0,220,0):cv::Scalar(0,0,255);
        cv::line(canvas,x,y,color,1); cv::circle(canvas,x,3,color,1); cv::circle(canvas,y,3,color,1);
    }
    cv::putText(canvas,name+" pair "+std::to_string(frame-1)+" -> "+std::to_string(frame)+" matches="+std::to_string(m.correspondences.size()),{20,45},cv::FONT_HERSHEY_SIMPLEX,1,{255,255,255},2);
    image(rec_,root+"/matches",canvas);

    camera(root+"/world/gt/current",b.ground_truth,gt_color);
    trajectory(root+"/world/gt/trajectory",b.ground_truth.camera_center(),gt_color);
    if (estimate) {
        camera(root+"/world/estimated/current", *estimate, est_color);
        if (individual) {
            // 프레임마다 별도 엔티티에 기록해 이전 선분을 유지하고 서로 연결하지 않습니다.
            const auto path = root + "/world/estimated/segments/" + std::to_string(frame);
            std::vector<rerun::encodings::Vec3D> endpoints{
                vec(a.ground_truth.camera_center()), vec(estimate->camera_center())};
            rec_.log(path, rerun::LineStrips3D({rerun::components::LineStrip3D(endpoints)})
                               .with_colors({est_color}).with_radii({0.01f}));
        } else {
            trajectory(root+"/world/estimated/trajectory", estimate->camera_center(), est_color);
        }
    } else {
        rec_.log(root+"/world/estimated/current",rerun::Clear(true));
    }
    std::ostringstream info; info<<std::setprecision(12);
    info<<"Mode: "<<(individual?"individual":"accumulated")<<"\nConfiguration: "<<name<<"\nCamera: "<<kapture::DatasetLoader::camera_id<<"\nFrame pair: "<<frame-1<<" -> "<<frame<<"\nTimestamps: "<<a.timestamp<<" -> "<<b.timestamp
        <<"\nKeypoints: "<<f1.keypoints.size()<<" / "<<f2.keypoints.size()<<"\nMatches before/after: "<<m.before_filtering<<" / "<<m.correspondences.size()
        <<"\nRANSAC inliers: "<<e.inliers<<" ratio="<<(m.correspondences.empty()?0.0:double(e.inliers)/m.correspondences.size())
        <<"\nEssential status: "<<(e.success?"ok":e.reason)<<"\nPose status: "<<(pose.success?"ok":pose.reason)
        <<"\nScale status: "<<scale.status<<" "<<scale.reason<<"\nGT scale (dataset units): ";
    if(scale.scale_valid) info<<scale.gt_scale; else info<<"unavailable";
    info<<"\nTranslation direction: "; if(pose.success) info<<pose.translation.t(); else info<<"unavailable";
    info<<(individual?"\nIndividual segment: ":"\nAccumulation: ")<<(estimate?"ok":reason)
        <<"\nMedian parallax degrees: "<<pose.median_parallax_degrees;
    // GT 상대 변환은 평가에만 사용하며 추정 모듈로 전달하지 않습니다.
    if(pose.success) {
        const auto errors = evaluate_relative_pose(a.ground_truth, b.ground_truth, pose);
        info<<"\nRelative rotation error degrees: "<<errors.rotation_degrees;
        if(errors.translation_direction_degrees) info<<"\nTranslation direction error degrees: "<<*errors.translation_direction_degrees;
        else info<<"\nTranslation direction error: unavailable (stationary GT)";
    } else info<<"\nRotation / translation direction errors: unavailable";
    if (individual && estimate) {
        info << "\nGT starting center: " << a.ground_truth.camera_center().transpose()
             << "\nGT ending center: " << b.ground_truth.camera_center().transpose()
             << "\nEstimated ending center: " << estimate->camera_center().transpose()
             << "\nGT-anchored endpoint error (dataset units): "
             << (estimate->camera_center() - b.ground_truth.camera_center()).norm();
    }
    rec_.log(root+"/info",rerun::TextDocument(info.str()));
}
// 실패한 프레임에서는 이전 추정 표시를 지우고 정답 궤적은 계속 기록합니다.
void RerunVisualizer::failure(const std::string& name,std::size_t frame,const kapture::Frame& b,const std::string& reason) {
    rec_.set_time_sequence("frame_index",frame); const std::string root="vo/"+name;
    rec_.log(root+"/matches",rerun::Clear(true));
    rec_.log(root+"/world/estimated/current",rerun::Clear(true));
    camera(root+"/world/gt/current",b.ground_truth,gt_color);
    trajectory(root+"/world/gt/trajectory",b.ground_truth.camera_center(),gt_color);
    rec_.log(root+"/info",rerun::TextDocument("Frame "+std::to_string(frame)+" timestamp="+std::to_string(b.timestamp)+"\nProcessing failed: "+reason));
}
}
