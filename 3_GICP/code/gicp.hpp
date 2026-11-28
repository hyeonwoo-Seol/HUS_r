#pragma once
#include <Eigen/Core>
#include <Eigen/LU>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

namespace gicp {
using Cloud = pcl::PointCloud<pcl::PointXYZ>;
struct Frame { std::int64_t timestamp; std::filesystem::path path; Eigen::Matrix4d reference; };
struct Options {
 std::filesystem::path dataset, output;
 std::string sensor="lidar0", mode="accumulated", initial="identity", rrd;
 int start=0, end=-1, iterations=64, neighbors=20, runs=3;
 double voxel=0.3, min_range=0, max_range=100, distance=2, epsilon=1e-6, max_fitness=1, max_gap=10, max_motion=20, max_rotation=3.141592653589793;
 bool benchmark=false, visualize=true;
};
struct Result { bool success=false; std::string reason; double fitness=std::numeric_limits<double>::quiet_NaN(); Eigen::Matrix4d transform=Eigen::Matrix4d::Identity(); };
std::vector<Frame> load_dataset(const Options& options);
Cloud::Ptr preprocess(const Cloud::ConstPtr& input, const Options& options);
Result register_pair(const Cloud::ConstPtr& source, const Cloud::ConstPtr& target, const Options& options, const Eigen::Matrix4d& guess);
double rotation_angle(const Eigen::Matrix3d& rotation);
}
