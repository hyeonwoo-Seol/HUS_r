#include "visualizer.hpp"
#include <pcl/common/transforms.h>
#include <sstream>
namespace {
rerun::encodings::Vec3D vec(const Eigen::Vector3d& p) {return {float(p.x()),float(p.y()),float(p.z())};}
void cloud(const rerun::RecordingStream& rec,const std::string& path,const gicp::Cloud& c,rerun::Color color) {
 std::vector<rerun::Position3D> points; points.reserve(c.size());
 for(const auto& p:c) if(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)) points.emplace_back(p.x,p.y,p.z);
 rec.log(path,rerun::Points3D(points).with_colors({color}).with_radii({0.025f}));
}
}
Visualizer::Visualizer(const std::string& output) { if(output.empty()) rec.spawn().throw_on_failure(); else rec.save(output).throw_on_failure(); }
void Visualizer::pair(int frame,std::int64_t timestamp,int segment,const gicp::Cloud& source,const gicp::Cloud& target,const gicp::Result& result,const Eigen::Matrix4d& pose,const Eigen::Matrix4d& ref) {
 rec.set_time_sequence("frame_index",frame);
 cloud(rec,"registration/before/source",source,{255,120,30}); cloud(rec,"registration/before/target",target,{30,170,255});
 cloud(rec,"registration/after/target",target,{30,170,255});
 if(result.success) { gicp::Cloud aligned; pcl::transformPointCloud(source,aligned,result.transform.cast<float>()); cloud(rec,"registration/after/source",aligned,{30,230,100}); }
 else rec.log("registration/after/source",rerun::Clear(true));
 auto path=std::to_string(segment); auto& e=estimated[segment]; auto& r=reference[segment];
 e.push_back(vec(pose.block<3,1>(0,3))); r.push_back(vec(ref.block<3,1>(0,3)));
 rec.log("trajectory/estimated/"+path,rerun::LineStrips3D({rerun::components::LineStrip3D(e)}).with_colors({rerun::Color(255,120,30)}));
 rec.log("trajectory/reference/"+path,rerun::LineStrips3D({rerun::components::LineStrip3D(r)}).with_colors({rerun::Color(0,220,180)}));
 std::vector<rerun::Position3D> origins(3,rerun::Position3D(vec(pose.block<3,1>(0,3)))); std::vector<rerun::Vector3D> axes;
 for(int i=0;i<3;++i) axes.emplace_back(vec(pose.block<3,3>(0,0).col(i)*0.5));
 rec.log("trajectory/axes",rerun::Arrows3D::from_vectors(axes).with_origins(origins).with_colors({rerun::Color(255,0,0),rerun::Color(0,255,0),rerun::Color(0,0,255)}));
 std::ostringstream info; info<<"Frame: "<<frame<<"\nTimestamp (us): "<<timestamp<<"\nStatus: "<<(result.success?"ok":result.reason)<<"\nFitness: "<<(result.success?std::to_string(result.fitness):"unavailable"); rec.log("info",rerun::TextDocument(info.str()));
}
