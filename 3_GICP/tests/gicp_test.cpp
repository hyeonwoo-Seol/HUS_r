#include "gicp.hpp"
#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <cmath>
#include <iostream>
#include <stdexcept>
void check(bool ok,const char* message) {if(!ok) throw std::runtime_error(message);}
int main() {
 using namespace gicp;
 Cloud::Ptr source(new Cloud);
 for(int x=0;x<8;++x) for(int y=0;y<7;++y) for(int z=0;z<4;++z) source->push_back(pcl::PointXYZ(x*.17f,y*.19f,z*.23f+.025f*std::sin(float(x*y))));
 Options o; o.neighbors=10; o.distance=1; o.max_fitness=.1; o.iterations=100; o.max_motion=10;
 auto same=register_pair(source,source,o,Eigen::Matrix4d::Identity());
 check(same.success && same.transform.isApprox(Eigen::Matrix4d::Identity(),1e-3),"identical registration");
 Eigen::Matrix4d expected=Eigen::Matrix4d::Identity(); expected.block<3,3>(0,0)=Eigen::AngleAxisd(.04,Eigen::Vector3d::UnitZ()).toRotationMatrix(); expected.block<3,1>(0,3)=Eigen::Vector3d(.04,-.03,.02);
 Cloud::Ptr target(new Cloud); pcl::transformPointCloud(*source,*target,expected.cast<float>());
 auto result=register_pair(source,target,o,Eigen::Matrix4d::Identity());
 check(result.success && result.transform.isApprox(expected,0.025),"source-to-target registration direction");
 Eigen::Matrix4d world_previous=Eigen::Matrix4d::Identity(); world_previous(0,3)=2;
 check((world_previous*result.transform).isApprox(world_previous*expected,0.025),"pose accumulation");
 Eigen::Matrix4d sw=expected.inverse(); check(sw.inverse().isApprox(expected,1e-10),"reference inversion");
 std::cout<<"GICP synthetic tests passed\n";
}
