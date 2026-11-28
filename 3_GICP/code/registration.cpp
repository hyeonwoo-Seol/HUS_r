#include "gicp.hpp"
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/gicp.h>
#include <algorithm>
#include <cmath>

namespace gicp {
Cloud::Ptr preprocess(const Cloud::ConstPtr& input,const Options& o) {
 Cloud::Ptr clean(new Cloud);
 for(const auto& p:*input) {
  if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)) continue;
  const double r=std::sqrt(double(p.x)*p.x+double(p.y)*p.y+double(p.z)*p.z);
  if(r>=o.min_range && r<=o.max_range) clean->push_back(p);
 }
 if(o.voxel<=0) return clean;
 pcl::VoxelGrid<pcl::PointXYZ> voxel; voxel.setInputCloud(clean); voxel.setLeafSize(o.voxel,o.voxel,o.voxel);
 Cloud::Ptr filtered(new Cloud); voxel.filter(*filtered); return filtered;
}
double rotation_angle(const Eigen::Matrix3d& r) { return std::acos(std::clamp((r.trace()-1)*0.5,-1.0,1.0)); }
Result register_pair(const Cloud::ConstPtr& source,const Cloud::ConstPtr& target,const Options& o,const Eigen::Matrix4d& guess) {
 Result out;
 if(source->size()<static_cast<size_t>(o.neighbors) || target->size()<static_cast<size_t>(o.neighbors)) {out.reason="insufficient_points";return out;}
 try {
  // PCL computes the covariance-weighted objective and maps current source to previous target.
  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ,pcl::PointXYZ> g;
  g.setInputSource(source); g.setInputTarget(target); g.setMaximumIterations(o.iterations);
  g.setMaxCorrespondenceDistance(o.distance); g.setCorrespondenceRandomness(o.neighbors); g.setTransformationEpsilon(o.epsilon);
  Cloud aligned; g.align(aligned,guess.cast<float>()); out.fitness=g.getFitnessScore(o.distance);
  out.transform=g.getFinalTransformation().cast<double>();
  if(!g.hasConverged()) out.reason="not_converged";
  else if(!out.transform.allFinite() || !std::isfinite(out.fitness)) out.reason="nonfinite_result";
  else if(out.fitness>o.max_fitness) out.reason="fitness_threshold";
  else {
   Eigen::Matrix3d r=out.transform.block<3,3>(0,0);
   if(!(r.transpose()*r).isApprox(Eigen::Matrix3d::Identity(),1e-3) || std::abs(r.determinant()-1)>1e-3) out.reason="invalid_rotation";
   else if(out.transform.block<3,1>(0,3).norm()>o.max_motion || rotation_angle(r)>o.max_rotation) out.reason="motion_threshold";
   else out.success=true;
  }
 } catch(const std::exception& e) { out.reason=std::string("registration_exception: ")+e.what(); }
 return out;
}
}
