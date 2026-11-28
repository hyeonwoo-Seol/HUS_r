// 시각 오도메트리 실행 진입점으로, 인접 프레임의 특징 매칭과 포즈 추정을 실행하고 결과를 저장·시각화합니다.

#include "dataset_loader.hpp"
#include "feature_matching.hpp"
#include "essential_estimator.hpp"
#include "pose_recovery.hpp"
#include "ground_truth.hpp"
#include "pose_accumulator.hpp"
#include "pose_evaluation.hpp"
#include "rerun_vo_visualizer.hpp"

#include <opencv2/imgcodecs.hpp>
#include <filesystem>
#include <chrono>
#include <memory>
#include <fstream>
#include <iomanip>
#include <map>
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace fs = std::filesystem;
namespace {
// 매칭 JPG의 선 굵기(픽셀). 값을 바꾼 뒤 다시 빌드하세요.
constexpr int kMatchLineThickness = 10;
constexpr int kMaxFeatures = 1000;
static_assert(kMatchLineThickness > 0, "Match line thickness must be positive");

// 아래 값 하나를 "accumulated" 또는 "individual"로 바꾼 뒤 다시 빌드하세요.
// "accumulated": 기존 방식입니다. 첫 프레임의 GT 포즈로 초기화하고 성공한 상대 변환을
// 순서대로 누적합니다. 전이가 실패하면 궤적을 중단하며 자동으로 다시 연결하지 않습니다.
// "individual": 프레임 쌍마다 첫 프레임의 GT 포즈에서 독립적으로 시작합니다.
// 기존 GT 이동 크기를 추정 이동 방향에 적용하고, 복원된 상대 회전과 이동으로 끝 포즈를 계산합니다.
// 성공한 쌍만 독립 선분으로 표시합니다. 선분들을 하나의 궤적으로 연결하지 않으며,
// 앞선 쌍이 실패해도 이후 프레임 쌍을 계속 처리합니다.
constexpr std::string_view kTrajectoryMode = "accumulated";

struct Config { const char* feature; const char* matcher; };
using Clock = std::chrono::steady_clock;
struct Timer {
    double& ms;
    Clock::time_point start = Clock::now();
    bool running = true;
    void stop() { if (running) { ms += std::chrono::duration<double, std::milli>(Clock::now() - start).count(); running = false; } }
    void resume() { if (!running) { start = Clock::now(); running = true; } }
    ~Timer() { stop(); }
};
template<class F> auto timed(double& ms, F&& f) { Timer timer{ms}; return f(); }
struct Performance { double extract1 = 0, extract2 = 0, match = 0, essential = 0, pose = 0, scale = 0, accumulation = 0, total = 0; };
struct PairStats {
    std::optional<std::size_t> keypoints1, keypoints2, before, matches;
    std::optional<int> ransac, cheirality;
    std::string essential_status, pose_status, reason;
};
struct PerformanceSummary { std::size_t pairs = 0, successful = 0; double total = 0; };

// 쉼표나 따옴표가 포함된 문자열도 CSV의 한 필드로 저장합니다.
void write_csv_text(std::ostream& out, const std::string& value) {
    out << '"';
    for (char ch : value) {
        if (ch == '"') out << '"';
        out << ch;
    }
    out << '"';
}

// 독립 프레임 쌍의 시작점, 끝점과 평가 오차를 한 행에 기록합니다.
void write_individual_segment(std::ostream& out, const Config& config, std::size_t frame,
                              const kapture::Frame& first, const kapture::Frame& second,
                              const char* pose_status, const vo::ScaledTranslation& scale,
                              const std::optional<kapture::Pose>& estimate,
                              const std::string& reason,
                              const std::optional<vo::RelativePoseErrors>& errors) {
    const Eigen::Vector3d start = first.ground_truth.camera_center();
    const Eigen::Vector3d end = second.ground_truth.camera_center();
    out << std::setprecision(17) << frame - 1 << ',' << frame << ','
        << first.timestamp << ',' << second.timestamp << ',' << config.feature << ','
        << config.matcher << ',' << pose_status << ',' << (estimate ? "ok" : "failed") << ',';
    write_csv_text(out, reason);
    out << ',' << start.x() << ',' << start.y() << ',' << start.z()
        << ',' << end.x() << ',' << end.y() << ',' << end.z() << ',';
    if (estimate) {
        const Eigen::Vector3d center = estimate->camera_center();
        out << center.x() << ',' << center.y() << ',' << center.z();
    } else {
        out << ",,";
    }
    out << ',';
    if (scale.scale_valid) out << scale.gt_scale;
    out << ',';
    if (errors) out << errors->rotation_degrees;
    out << ',';
    if (errors && errors->translation_direction_degrees) out << *errors->translation_direction_degrees;
    out << ',';
    if (estimate) out << (estimate->camera_center() - end).norm();
    out << '\n';
    if (!out) throw std::runtime_error("Failed writing individual segment");
}

// 후속 단계에서 재사용할 수 있도록 특징점, 디스크립터와 매칭을 저장합니다.
void save_result(const fs::path& path, const kapture::Frame& a, const kapture::Frame& b,
                 const vo::Features& f1, const vo::Features& f2, const vo::Matches& matches, const vo::EssentialResult& essential, const vo::RelativePose& pose, const vo::ScaledTranslation& scaled) {
    cv::FileStorage out(path.string(), cv::FileStorage::WRITE);
    if (!out.isOpened()) throw std::runtime_error("Cannot open result file: " + path.string());
    // FileStorage에서 이식 가능한 int64 스칼라를 지원하지 않으므로 문자열로 저장합니다.
    out << "timestamp_first" << std::to_string(a.timestamp) << "timestamp_second" << std::to_string(b.timestamp);
    out << "image_first" << a.image_path.string() << "image_second" << b.image_path.string();
    out << "keypoints_first" << f1.keypoints << "keypoints_second" << f2.keypoints;
    out << "descriptors_first" << f1.descriptors << "descriptors_second" << f2.descriptors;
    out << "matches" << "[";
    for (const auto& m : matches.correspondences)
        out << "{" << "query_index" << m.queryIdx << "train_index" << m.trainIdx << "distance" << m.distance << "}";
    out << "]";
    out << "essential_status" << (essential.success ? "ok" : "failed") << "essential_reason" << essential.reason;
    out << "essential_matrix" << essential.matrix << "inlier_mask" << essential.inlier_mask;
    out << "inlier_count" << essential.inliers << "ransac_threshold_normalized" << essential.normalized_threshold;
    out << "pose_status" << (pose.success ? "ok" : "failed") << "pose_reason" << pose.reason;
    out << "relative_rotation" << pose.rotation << "translation_direction" << pose.translation;
    out << "cheirality_mask" << pose.cheirality_mask << "cheirality_inliers" << pose.inliers << "median_parallax_degrees" << pose.median_parallax_degrees;
    out << "scale_status" << scaled.status << "scale_reason" << scaled.reason << "gt_scale_valid" << int(scaled.scale_valid);
    if (scaled.scale_valid) out << "gt_scale" << scaled.gt_scale;
    out << "scaled_translation" << scaled.translation;
    out.release();
    if (!fs::exists(path) || fs::file_size(path) == 0) throw std::runtime_error("Failed to write " + path.string());
}
}
int main(int argc, char** argv) {
    if (argc > 9) {
        std::cerr << "Usage: " << argv[0] << " [dataset_root] [output_directory] [models_directory] [pair_count] [recording.rrd|--viewer|--benchmark] [SIFT_BF|ORB_BF|ALIKED_BF|DISK_BF|ALIKED_LightGlue|DISK_LightGlue] [warmup_passes] [repetitions]\n";
        return 1;
    }
    try {
        if (kTrajectoryMode != "accumulated" && kTrajectoryMode != "individual") {
            throw std::invalid_argument("Invalid kTrajectoryMode: '" + std::string(kTrajectoryMode)
                                        + "'. Use 'accumulated' or 'individual'.");
        }
        const bool benchmark = argc > 5 && std::string(argv[5]) == "--benchmark";
        if (argc > 6 && !benchmark) throw std::invalid_argument("Configuration selection requires --benchmark");
        const std::string selected = argc > 6 ? argv[6] : "";
        if (benchmark && selected.empty()) throw std::invalid_argument("Select one configuration, or use tools/benchmark.py to run all configurations in separate processes");
        auto count_arg = [&](int index, unsigned long fallback, bool allow_zero) {
            if (argc <= index) return fallback;
            const std::string value = argv[index];
            if (value.empty() || value.find_first_not_of("0123456789") != std::string::npos) throw std::invalid_argument("Invalid benchmark pass count");
            const auto n = std::stoul(value);
            if ((!allow_zero && n == 0) || n > 100000) throw std::invalid_argument("Invalid benchmark pass count");
            return n;
        };
        if (!benchmark && argc > 7) throw std::invalid_argument("Pass counts require --benchmark");
        const auto warmups = benchmark ? count_arg(7, 1, true) : 0;
        const auto repetitions = benchmark ? count_arg(8, 10, false) : 1;
        const auto initialization_start = Clock::now();
        const bool individual = kTrajectoryMode == "individual";
        const kapture::DatasetLoader dataset(argc > 1 ? argv[1] : "../dataset");
        fs::path output = argc > 2 ? argv[2] : "vo_results";
        if (individual) output /= kTrajectoryMode;
        const std::string models = argc > 3 ? argv[3] : VO_MODELS_DIRECTORY;
        const auto pair_count = argc > 4 ? std::stoul(argv[4]) : dataset.size() - 1;
        if (pair_count == 0 || pair_count >= dataset.size()) throw std::invalid_argument("pair_count must be 1..9");
        fs::create_directories(output);
        std::ofstream summary(benchmark ? fs::path("/dev/null") : output / "summary.csv");
        if (!summary) throw std::runtime_error("Cannot write summary.csv");
        summary << "pair,first_timestamp,second_timestamp,extractor,matcher,status,keypoints_first,keypoints_second,matches_before,matches_after,extract_first_ms,extract_second_ms,match_ms,essential_status,inliers,inlier_ratio,essential_reason,pose_status,pose_inliers,median_parallax_degrees,pose_reason,scale_status,gt_scale,scale_reason,reason\n";
        summary << std::fixed << std::setprecision(3);
        fs::path recording = argc > 5 ? fs::path(argv[5]) : output / "visual_odometry.rrd";
        if (!benchmark && individual && argc > 5 && recording != "--viewer") {
            recording = recording.parent_path() / kTrajectoryMode / recording.filename();
            fs::create_directories(recording.parent_path());
        }
        std::unique_ptr<vo::RerunVisualizer> viewer;
        if (!benchmark) viewer = std::make_unique<vo::RerunVisualizer>(recording.string(), VO_BLUEPRINT);
        auto first = dataset.load_frame(0);
        // 각 특징 추출기와 호환되는 매칭 방법을 비교합니다.
        const Config configs[] = {{"SIFT", "BF"}, {"ORB", "BF"}, {"ALIKED", "BF"},
                                  {"DISK", "BF"}, {"ALIKED", "LightGlue"}, {"DISK", "LightGlue"}};
        if (!selected.empty()) {
            bool found = false;
            for (const auto& config : configs) if (selected == std::string(config.feature) + "_" + config.matcher) found = true;
            if (!found) throw std::invalid_argument("Unknown benchmark configuration: " + selected);
        }
        if (benchmark && (fs::exists(output / "performance_pairs.csv") || fs::exists(output / "performance_summary.csv") || fs::exists(output / "performance_repetitions.csv") || fs::exists(output / "initialization.csv") || fs::exists(output / "benchmark_statistics.csv")))
            throw std::runtime_error("Benchmark output already exists; choose a new output directory");
        std::ofstream perf_pairs(output / "performance_pairs.csv"), perf_summary(output / "performance_summary.csv");
        if (!perf_pairs || !perf_summary) throw std::runtime_error("Cannot write performance CSV files");
        if (benchmark) perf_pairs << "repetition,";
        perf_pairs << "pair,extractor,matcher,status,extract_first_ms,extract_second_ms,match_ms,essential_ms,pose_ms,scale_ms,accumulation_ms,total_algorithm_ms";
        if (benchmark) perf_pairs << ",keypoints_first,keypoints_second,matches_before,matches_after,ransac_inliers,inlier_ratio,cheirality_inliers,essential_status,pose_status,failure_reason";
        perf_pairs << '\n' << std::fixed << std::setprecision(6);
        if (benchmark) perf_summary << "extractor,matcher,stage,repetitions,mean_ms,median_ms,min_ms,max_ms,stddev_ms\n";
        else perf_summary << "extractor,matcher,processed_pairs,successful_pairs,failed_pairs,total_algorithm_ms,average_algorithm_ms,cpu_instructions,flops,measurement_method,measurement_scope\n";
        perf_summary << std::fixed << std::setprecision(6);
        std::ofstream perf_repetitions;
        if (benchmark) {
            perf_repetitions.open(output / "performance_repetitions.csv");
            if (!perf_repetitions) throw std::runtime_error("Cannot write repetition CSV");
            perf_repetitions << "repetition,extractor,matcher,processed_pairs,successful_pairs,failed_pairs,extract_first_ms,extract_second_ms,match_ms,essential_ms,pose_ms,scale_ms,accumulation_ms,total_algorithm_ms\n" << std::fixed << std::setprecision(6);
        }
        std::vector<std::array<double, 8>> samples;
        std::vector<std::vector<PairStats>> statistic_samples;
        std::vector<PairStats> pair_statistics;
        const char* stage_names[] = {"extract_first_ms", "extract_second_ms", "match_ms", "essential_ms", "pose_ms", "scale_ms", "accumulation_ms", "total_algorithm_ms"};
        std::map<std::string, PerformanceSummary> performance;
        struct Track { std::optional<vo::PoseAccumulator> accumulator; std::ofstream file; };
        std::map<std::string, Track> tracks;
        auto write_track = [](Track& track, std::size_t index, std::int64_t timestamp, const std::string& status, const std::string& reason) {
            auto& f = track.file;
            f << index << ',' << timestamp << ',' << status << ",\"";
            for (char ch : reason) { if (ch == '"') f << '"'; f << ch; }
            f << "\"," << std::setprecision(17);
            if (track.accumulator->valid()) {
                auto center = track.accumulator->camera_center();
                f << center.x() << ',' << center.y() << ',' << center.z();
                const auto& T = track.accumulator->world_to_camera();
                for (int i=0;i<3;++i) for (int j=0;j<4;++j) f << ',' << T(i,j);
            } else { for (int i=0;i<14;++i) f << ','; }
            f << '\n';
            if (!f) throw std::runtime_error("Cannot write trajectory");
        };
        for (const auto& config : configs) {
            std::string name=std::string(config.feature)+"_"+config.matcher;
            if (!selected.empty() && selected != name) continue;
            auto& track = tracks[name];
            if (!benchmark) track.file.open(output / (name + (individual ? "_individual_segments.csv" : "_trajectory.csv")));
            if (!benchmark && !track.file) throw std::runtime_error("Cannot open pose output: " + name);
            if (individual && !benchmark) {
                track.file << "start_frame_index,end_frame_index,start_timestamp,end_timestamp,extractor,matcher,"
                              "pose_status,segment_status,reason,gt_start_x,gt_start_y,gt_start_z,gt_end_x,gt_end_y,gt_end_z,"
                              "estimated_end_x,estimated_end_y,estimated_end_z,gt_scale,relative_rotation_error_degrees,"
                              "relative_translation_direction_error_degrees,gt_anchored_endpoint_error\n";
            } else if (!individual) {
                track.accumulator.emplace(first.ground_truth);
                if (!track.accumulator->valid()) throw std::runtime_error("Cannot initialize trajectory: " + name);
                if (!benchmark) {
                    track.file << "frame_index,timestamp,status,reason,center_x,center_y,center_z,r00,r01,r02,tx,r10,r11,r12,ty,r20,r21,r22,tz\n";
                    write_track(track, kapture::DatasetLoader::start_frame_index, first.timestamp, "initial", "");
                }
            }
            if (viewer) viewer->initial(name, first, individual);
        }
        const double initialization_ms = std::chrono::duration<double, std::milli>(Clock::now() - initialization_start).count();
        const auto initial_rng = cv::theRNG().state;
        bool errors = false;
        for (unsigned long pass = 0; pass < warmups + repetitions; ++pass) {
        const bool measured = pass >= warmups;
        const auto repetition = pass - (measured ? warmups : pass);
        if (pass) {
            first = dataset.load_frame(0);
            for (auto& entry : tracks) if (!individual) entry.second.accumulator.emplace(first.ground_truth);
        }
        if (benchmark) cv::theRNG().state = initial_rng;
        performance.clear();
        std::array<double, 8> totals{};
        pair_statistics.clear();
        // 인접 프레임은 원래 순서대로 처리합니다.
        for (std::size_t i = 0; i < pair_count; ++i) {
            auto second = dataset.load_frame(i + 1);
            const auto frame = kapture::DatasetLoader::start_frame_index + i + 1;
            for (const auto& config : configs) {
                const std::string name = std::string(config.feature) + "_" + config.matcher;
                if (!selected.empty() && selected != name) continue;
                summary << i << ',' << first.timestamp << ',' << second.timestamp << ',' << config.feature << ',' << config.matcher << ',';
                auto& track = tracks.at(name);
                bool trajectory_written = false;
                const char* pose_status = "not_run";
                vo::ScaledTranslation scaled;
                Performance perf;
                PairStats pair_stats;
                bool succeeded = false;
                Timer total{perf.total};
                try {
                    const auto f1 = timed(perf.extract1, [&] { return vo::extract_features(first.bgr, config.feature, kMaxFeatures, models); });
                    if (benchmark) { total.stop(); pair_stats.keypoints1 = f1.keypoints.size(); total.resume(); }
                    const auto f2 = timed(perf.extract2, [&] { return vo::extract_features(second.bgr, config.feature, kMaxFeatures, models); });
                    if (benchmark) { total.stop(); pair_stats.keypoints2 = f2.keypoints.size(); total.resume(); }
                    const auto matches = timed(perf.match, [&] { return std::string(config.matcher) == "LightGlue"
                        ? vo::match_lightglue(f1, f2, config.feature, models) : vo::match_bf(f1, f2, config.feature); });
                    if (benchmark) { total.stop(); pair_stats.before = matches.before_filtering; pair_stats.matches = matches.correspondences.size(); total.resume(); }
                    const auto essential = timed(perf.essential, [&] { return vo::estimate_essential(f1, f2, matches, first.calibration); });
                    if (benchmark) { total.stop(); pair_stats.ransac = essential.measured_inliers; pair_stats.essential_status = essential.success ? "ok" : "failed"; if (!essential.success) pair_stats.reason = essential.reason; total.resume(); }
                    const auto pose = timed(perf.pose, [&] { return vo::recover_relative_pose(f1, f2, matches, first.calibration, essential); });
                    if (benchmark) { total.stop(); pair_stats.cheirality = pose.measured_inliers; pair_stats.pose_status = pose.success ? "ok" : "failed"; if (!pose.success) pair_stats.reason = pose.reason; total.resume(); }
                    pose_status = pose.success ? "ok" : "failed";
                    scaled = timed(perf.scale, [&] { return vo::apply_ground_truth_scale(first.ground_truth, second.ground_truth, pose); });
                    const std::string stem = name + "_pair_" + std::to_string(i);
                    if (!benchmark) {
                        total.stop();
                        save_result(output / (stem + ".yml.gz"), first, second, f1, f2, matches, essential, pose, scaled);
                        cv::Mat visualization;
                        cv::drawMatches(first.bgr, f1.keypoints, second.bgr, f2.keypoints, matches.correspondences,
                                    visualization, kMatchLineThickness, cv::Scalar::all(-1), cv::Scalar::all(-1), {},
                                    cv::DrawMatchesFlags::NOT_DRAW_SINGLE_POINTS);
                        if (!cv::imwrite((output / (stem + ".jpg")).string(), visualization))
                            throw std::runtime_error("Cannot write match visualization");
                        total.resume();
                    }
                    // 독립 모드는 매 쌍의 정답 시작 포즈로 새 누적기를 만듭니다.
                    Timer accumulation{perf.accumulation};
                    std::optional<vo::PoseAccumulator> pair_accumulator;
                    if (individual) pair_accumulator.emplace(first.ground_truth);
                    auto& accumulator = individual ? *pair_accumulator : *track.accumulator;
                    const bool previously_valid = accumulator.valid();
                    const bool advanced = accumulator.advance(pose, scaled);
                    std::optional<kapture::Pose> estimate;
                    if (advanced) {
                        const auto& T = accumulator.world_to_camera();
                        estimate = kapture::Pose{T.block<3, 3>(0, 0), T.block<3, 1>(0, 3)};
                    }
                    accumulation.stop();
                    succeeded = pose.success && advanced;
                    total.stop();
                    if (benchmark && !advanced && pair_stats.reason.empty()) pair_stats.reason = accumulator.reason();
                    if (!benchmark && individual) {
                        std::optional<vo::RelativePoseErrors> pose_errors;
                        if (pose.success) pose_errors = vo::evaluate_relative_pose(first.ground_truth, second.ground_truth, pose);
                        write_individual_segment(track.file, config, frame, first, second, pose_status,
                                                 scaled, estimate, accumulator.reason(), pose_errors);
                    } else if (!benchmark) {
                        write_track(track, frame, second.timestamp,
                                    advanced ? "ok" : previously_valid ? "transition_failed" : "blocked",
                                    accumulator.reason());
                    }
                    trajectory_written = true;
                    if (viewer) viewer->pair(name, frame, first, second, f1, f2, matches, essential, pose,
                                scaled, estimate, accumulator.reason(), individual);
                    summary << "ok," << f1.keypoints.size() << ',' << f2.keypoints.size() << ',' << matches.before_filtering << ','
                            << matches.correspondences.size() << ',' << f1.extraction_ms << ',' << f2.extraction_ms << ',' << matches.matching_ms << ',' << (essential.success ? "ok" : "failed") << ',' << essential.inliers << ','
                            << (matches.correspondences.empty() ? 0.0 : double(essential.inliers) / matches.correspondences.size()) << ",\"";
                    for (char c : essential.reason) { if (c == '"') summary << '"'; summary << c; }
                    summary << "\"," << (pose.success ? "ok" : "failed") << ',' << pose.inliers << ',' << pose.median_parallax_degrees << ",\"";
                    for (char c : pose.reason) { if (c == '"') summary << '"'; summary << c; }
                    summary << "\"," << scaled.status << ',';
                    if (scaled.scale_valid) summary << std::setprecision(12) << scaled.gt_scale << std::setprecision(3);
                    summary << ",\"";
                    for (char c : scaled.reason) { if (c == '"') summary << '"'; summary << c; }
                    summary << "\",\n";
                    std::cout << stem << ": " << matches.correspondences.size() << " matches\n";
                } catch (const std::exception& e) {
                    // 한 조합의 실패를 기록하고 나머지 조합은 계속 실행합니다.
                    total.stop();
                    succeeded = false;
                    errors = true;
                    if (!trajectory_written && !benchmark) {
                        const std::string reason = std::string("processing error: ") + e.what();
                        if (individual) {
                            write_individual_segment(track.file, config, frame, first, second, pose_status,
                                                     scaled, std::nullopt, reason, std::nullopt);
                        } else {
                            const bool previously_valid = track.accumulator->valid();
                            track.accumulator->interrupt(reason);
                            write_track(track, frame, second.timestamp,
                                        previously_valid ? "transition_failed" : "blocked", track.accumulator->reason());
                        }
                    }
                    if (benchmark && !individual && !trajectory_written) track.accumulator->interrupt(std::string("processing error: ") + e.what());
                    if (viewer) viewer->failure(name, frame, second, e.what());
                    // 쉼표와 따옴표가 포함된 오류 메시지를 CSV 필드로 이스케이프합니다.
                    std::string reason = e.what();
                    if (benchmark) pair_stats.reason = reason;
                    std::string escaped;
                    for (char c : reason) { if (c == '"') escaped += '"'; escaped += c; }
                    summary << "error,,,,,,,,,,,,,,,,,,,\"" << escaped << "\"\n";
                    std::cerr << config.feature << " pair " << i << ": " << reason << '\n';
                }
                if (!measured) continue;
                auto& stats = performance[name];
                ++stats.pairs;
                stats.successful += succeeded;
                stats.total += perf.total;
                if (benchmark) {
                    const std::array<double, 8> values = {perf.extract1, perf.extract2, perf.match, perf.essential, perf.pose, perf.scale, perf.accumulation, perf.total};
                    for (std::size_t j = 0; j < totals.size(); ++j) totals[j] += values[j];
                    perf_pairs << repetition << ',';
                }
                perf_pairs << i << ',' << config.feature << ',' << config.matcher << ',' << (succeeded ? "ok" : "failed")
                           << ',' << perf.extract1 << ',' << perf.extract2 << ',' << perf.match << ',' << perf.essential
                           << ',' << perf.pose << ',' << perf.scale << ',' << perf.accumulation << ',' << perf.total;
                if (benchmark) {
                    auto field = [&](const auto& value) { perf_pairs << ','; if (value) perf_pairs << *value; };
                    field(pair_stats.keypoints1); field(pair_stats.keypoints2); field(pair_stats.before); field(pair_stats.matches);
                    field(pair_stats.ransac);
                    perf_pairs << ',';
                    if (pair_stats.ransac && pair_stats.matches && *pair_stats.matches) perf_pairs << double(*pair_stats.ransac) / *pair_stats.matches;
                    field(pair_stats.cheirality);
                    perf_pairs << ','; write_csv_text(perf_pairs, pair_stats.essential_status);
                    perf_pairs << ','; write_csv_text(perf_pairs, pair_stats.pose_status);
                    perf_pairs << ','; write_csv_text(perf_pairs, pair_stats.reason);
                    pair_statistics.push_back(std::move(pair_stats));
                }
                perf_pairs << '\n';
            }
            first = std::move(second);
        }
        if (!measured) continue;
        for (const auto& config : configs) {
            const std::string name = std::string(config.feature) + "_" + config.matcher;
            if (!selected.empty() && selected != name) continue;
            const auto& stats = performance.at(name);
            if (benchmark) {
                samples.push_back(totals);
                statistic_samples.push_back(pair_statistics);
                perf_repetitions << repetition << ',' << config.feature << ',' << config.matcher << ',' << stats.pairs << ',' << stats.successful << ',' << stats.pairs - stats.successful;
                for (double value : totals) perf_repetitions << ',' << value;
                perf_repetitions << '\n';
                continue;
            }
            perf_summary << config.feature << ',' << config.matcher << ',' << stats.pairs << ',' << stats.successful << ','
                         << stats.pairs - stats.successful << ',' << stats.total << ',' << stats.total / stats.pairs
                         << ",unavailable,unavailable,steady_clock,algorithm calls including model initialization; excluding image loading and output\n";
        }
        }
        if (benchmark) {
            const auto split = selected.find('_');
            const auto feature = selected.substr(0, split), matcher = selected.substr(split + 1);
            for (std::size_t j = 0; j < 8; ++j) {
                std::vector<double> values;
                double mean = 0;
                for (const auto& sample : samples) { values.push_back(sample[j]); mean += sample[j]; }
                mean /= values.size();
                std::sort(values.begin(), values.end());
                const auto n = values.size();
                const double median = n % 2 ? values[n / 2] : (values[n / 2 - 1] + values[n / 2]) / 2;
                double variance = 0;
                for (double value : values) variance += (value - mean) * (value - mean);
                perf_summary << feature << ',' << matcher << ',' << stage_names[j] << ',' << n << ',' << mean << ',' << median << ',' << values.front() << ',' << values.back() << ',' << std::sqrt(variance / n) << '\n';
            }
            std::ofstream stats_file(output / "benchmark_statistics.csv");
            stats_file << "extractor,matcher,repetition,processed_pairs,mean_keypoints_first,mean_keypoints_second,mean_matches_after,mean_ransac_inliers,mean_cheirality_inliers,successful_poses,failed_poses,not_run_poses\n" << std::fixed << std::setprecision(6);
            std::array<double, 9> across{};
            std::array<std::size_t, 9> available{};
            for (std::size_t rep = 0; rep < statistic_samples.size(); ++rep) {
                const auto& pairs = statistic_samples[rep];
                std::array<double, 5> sums{};
                std::array<std::size_t, 5> counts{};
                std::size_t success = 0, failed = 0;
                for (const auto& p : pairs) {
                    const std::array<std::optional<double>, 5> values = {p.keypoints1, p.keypoints2, p.matches, p.ransac, p.cheirality};
                    for (std::size_t j = 0; j < values.size(); ++j) if (values[j]) { sums[j] += *values[j]; ++counts[j]; }
                    success += p.pose_status == "ok"; failed += p.pose_status == "failed";
                }
                stats_file << feature << ',' << matcher << ',' << rep << ',' << pairs.size();
                across[0] += pairs.size(); ++available[0];
                for (std::size_t j = 0; j < sums.size(); ++j) {
                    stats_file << ',';
                    if (counts[j]) { const double mean = sums[j] / counts[j]; stats_file << mean; across[j + 1] += mean; ++available[j + 1]; }
                }
                const std::array<std::size_t, 3> pose_counts = {success, failed, pairs.size() - success - failed};
                for (std::size_t j = 0; j < pose_counts.size(); ++j) { stats_file << ',' << pose_counts[j]; across[j + 6] += pose_counts[j]; ++available[j + 6]; }
                stats_file << '\n';
            }
            stats_file << feature << ',' << matcher << ",mean";
            for (std::size_t j = 0; j < across.size(); ++j) { stats_file << ','; if (available[j]) stats_file << across[j] / available[j]; }
            stats_file << '\n';
            stats_file.flush();
            if (!stats_file) throw std::runtime_error("Failed writing benchmark statistics");
            std::ofstream init(output / "initialization.csv");
            init << "extractor,matcher,initialization_ms,warmup_passes,repetitions,configured_feature_limit,extractor_model\n" << std::setprecision(9) << feature << ',' << matcher << ',' << initialization_ms << ',' << warmups << ',' << repetitions << ',';
            if (feature != "ALIKED") init << kMaxFeatures;
            init << ',';
            if (feature == "ALIKED") init << "aliked-n16rot-top1k-640.onnx";
            else if (feature == "DISK") init << "disk.onnx";
            init << '\n';
            init.close();
            perf_repetitions.flush();
            if (!init || !perf_repetitions) throw std::runtime_error("Failed writing benchmark CSV files");
        }
        perf_pairs.flush(); perf_summary.flush();
        if (!perf_pairs || !perf_summary) throw std::runtime_error("Failed writing performance CSV files");
        summary.flush();
        if (!summary) throw std::runtime_error("Failed writing summary.csv");
        return errors ? 1 : 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        return 1;
    }
}
