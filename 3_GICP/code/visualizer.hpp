#pragma once
#include "gicp.hpp"
#include <rerun.hpp>
#include <map>
class Visualizer {
 rerun::RecordingStream rec{"lidar_odometry_gicp"};
 std::map<int,std::vector<rerun::encodings::Vec3D>> estimated, reference;
public:
 explicit Visualizer(const std::string& output);
 void pair(int frame,std::int64_t timestamp,int segment,const gicp::Cloud& source,const gicp::Cloud& target,const gicp::Result& result,const Eigen::Matrix4d& pose,const Eigen::Matrix4d& ref);
};
