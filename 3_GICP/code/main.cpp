#include "gicp.hpp"
#include "visualizer.hpp"
#include <pcl/io/pcd_io.h>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <limits>
#include <cstdlib>
#include <stdexcept>

using namespace gicp;
namespace {
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
void usage() {std::cout<<"lidar_odometry_gicp [--dataset sensors_dir] [--sensor lidar0|lidar1] [--start-frame N] [--end-frame N] [--mode accumulated|individual] [--voxel-size M] [--min-range M] [--max-range M] [--max-iterations N] [--max-correspondence-distance M] [--covariance-neighbors N] [--transformation-epsilon X] [--max-fitness-score X] [--max-time-gap S] [--max-motion M] [--max-rotation RAD] [--initial-guess identity|previous] [--benchmark] [--benchmark-runs N] [--no-visualization] [--save-rrd PATH] [--output-dir DIR]\n";}
Options parse(int argc,char** argv) {
 Options o; o.dataset=std::filesystem::path(GICP_PROJECT_DIR)/"../dataset/LiDAR_GangnamStation_B2/B2/release/mapping_lidar_only/sensors"; o.output=std::filesystem::path(GICP_PROJECT_DIR)/"results";
 for(int i=1;i<argc;++i) {std::string a=argv[i]; if(a=="--help") {usage();std::exit(0);} if(a=="--benchmark") {o.benchmark=true;continue;} if(a=="--no-visualization") {o.visualize=false;continue;}
  if(i+1==argc) throw std::runtime_error("Missing value for "+a); std::string v=argv[++i];
  if(a=="--dataset") o.dataset=v; else if(a=="--sensor") o.sensor=v; else if(a=="--start-frame") o.start=std::stoi(v); else if(a=="--end-frame") o.end=std::stoi(v); else if(a=="--mode") o.mode=v;
  else if(a=="--voxel-size") o.voxel=std::stod(v); else if(a=="--min-range") o.min_range=std::stod(v); else if(a=="--max-range") o.max_range=std::stod(v); else if(a=="--max-iterations") o.iterations=std::stoi(v);
  else if(a=="--max-correspondence-distance") o.distance=std::stod(v); else if(a=="--covariance-neighbors") o.neighbors=std::stoi(v); else if(a=="--transformation-epsilon") o.epsilon=std::stod(v); else if(a=="--max-fitness-score") o.max_fitness=std::stod(v);
  else if(a=="--max-time-gap") o.max_gap=std::stod(v); else if(a=="--max-motion") o.max_motion=std::stod(v); else if(a=="--max-rotation") o.max_rotation=std::stod(v); else if(a=="--initial-guess") o.initial=v;
  else if(a=="--benchmark-runs") o.runs=std::stoi(v); else if(a=="--save-rrd") o.rrd=v; else if(a=="--output-dir") o.output=v; else throw std::runtime_error("Unknown option: "+a);
 }
 if((o.sensor!="lidar0"&&o.sensor!="lidar1") || (o.mode!="individual"&&o.mode!="accumulated") || (o.initial!="identity"&&o.initial!="previous") || o.start<0 || o.end < -1 || o.iterations<1 || o.neighbors<3 || o.runs<1) throw std::runtime_error("Invalid option value");
 for(double v:{o.voxel,o.min_range,o.max_range,o.distance,o.epsilon,o.max_fitness,o.max_gap,o.max_motion,o.max_rotation}) if(!std::isfinite(v)) throw std::runtime_error("Non-finite option");
 if(o.voxel<0 || o.min_range<0 || o.max_range<=o.min_range || o.distance<=0 || o.epsilon<=0 || o.max_fitness<0 || o.max_gap<=0 || o.max_motion<=0 || o.max_rotation<=0) throw std::runtime_error("Invalid threshold");
 auto root=std::filesystem::weakly_canonical(std::filesystem::path(GICP_PROJECT_DIR)/"results"); auto dir=std::filesystem::weakly_canonical(o.output);
 auto rel=dir.lexically_relative(root); if(rel.empty() || (!rel.empty() && *rel.begin()=="..")) throw std::runtime_error("Output directory must be inside 3_GICP/results");
 if(!o.rrd.empty()) {auto file=std::filesystem::weakly_canonical(o.rrd); auto r=file.lexically_relative(root); if(r.empty() || *r.begin()=="..") throw std::runtime_error("RRD must be inside 3_GICP/results"); o.rrd=file.string();}
 return o;
}
std::ofstream output(const std::filesystem::path& p) {std::ofstream f(p); if(!f) throw std::runtime_error("Cannot write "+p.string()); f<<std::setprecision(15);return f;}
void header_matrix(std::ostream& f,const std::string& name) {for(int r=0;r<3;++r) for(int c=0;c<4;++c) f<<','<<name<<r<<c;}
void matrix(std::ostream& f,const Eigen::Matrix4d& m) {for(int r=0;r<3;++r) for(int c=0;c<4;++c) f<<','<<m(r,c);}
void missing_matrix(std::ostream& f) {for(int i=0;i<12;++i) f<<",NA";}
struct Stats {double total=0,loading=0,preprocessing=0,registration=0,accumulation=0,fitness=0; int pairs=0,success=0;};
Stats run(const Options& o,const std::vector<Frame>& frames,bool write) {
 auto total=Clock::now(); Stats stats; std::unique_ptr<Visualizer> vis;
 if(write && o.visualize && !o.benchmark) vis=std::make_unique<Visualizer>(o.rrd);
 std::ofstream pairs,traj,ref,metrics;
 if(write) {
  auto prefix=o.output/("GICP_"+o.sensor+"_"); pairs=output(prefix.string()+"individual_segments.csv"); traj=output(prefix.string()+"trajectory_accu.csv"); ref=output(prefix.string()+"reference_trajectory.csv"); metrics=output(prefix.string()+"registration_metrics.csv");
  pairs<<"target_frame,source_frame,target_timestamp_us,source_timestamp_us,sensor,dt_s,success,reason,segment,fitness,relative_translation_error,relative_rotation_error_rad"; header_matrix(pairs,"T_prev_curr_"); pairs<<'\n';
  traj<<"frame,timestamp_us,segment,ate"; header_matrix(traj,"T_segment_sensor_"); traj<<'\n'; ref<<"frame,timestamp_us,sensor"; header_matrix(ref,"T_world_sensor_"); ref<<'\n';
  metrics<<"target_frame,source_frame,dt_s,success,reason,target_original,source_original,target_filtered,source_filtered,correspondences,correspondence_ratio,fitness\n";
 }
 Eigen::Matrix4d pose=Eigen::Matrix4d::Identity(), origin=frames[o.start].reference, guess=pose; int segment=0; double ate2=0,rpe2=0,rot2=0; int ate_n=0,rpe_n=0;
 auto write_frame=[&](int i, bool evaluate) {if(!write) return; Eigen::Matrix4d normalized=origin.inverse()*frames[i].reference; double error=(pose.block<3,1>(0,3)-normalized.block<3,1>(0,3)).norm(); if(evaluate) {ate2+=error*error; ++ate_n;} traj<<i<<','<<frames[i].timestamp<<','<<segment<<','; if(evaluate) traj<<error; else traj<<"NA"; matrix(traj,pose); traj<<'\n'; ref<<i<<','<<frames[i].timestamp<<','<<o.sensor; matrix(ref,frames[i].reference); ref<<'\n';};
 write_frame(o.start,true);
 Cloud::Ptr target(new Cloud); auto t=Clock::now(); if(pcl::io::loadPCDFile(frames[o.start].path.string(),*target)<0) throw std::runtime_error("Cannot load "+frames[o.start].path.string()); stats.loading+=elapsed(t);
 t=Clock::now(); Cloud::Ptr filtered_target=preprocess(target,o); stats.preprocessing+=elapsed(t);
 for(int i=o.start+1;i<=o.end;++i) {
  ++stats.pairs; auto dt=double(frames[i].timestamp-frames[i-1].timestamp)/1e6;
  Cloud::Ptr source(new Cloud); t=Clock::now(); int loaded=pcl::io::loadPCDFile(frames[i].path.string(),*source); stats.loading+=elapsed(t); if(loaded<0) throw std::runtime_error("Cannot load "+frames[i].path.string());
  t=Clock::now(); auto filtered_source=preprocess(source,o); stats.preprocessing+=elapsed(t);
  Result result; result.fitness=std::numeric_limits<double>::quiet_NaN();
  if(dt<=0 || dt>o.max_gap) result.reason="time_gap";
  else {t=Clock::now(); result=register_pair(filtered_source,filtered_target,o,guess); stats.registration+=elapsed(t);}
  double trans_error=0,rot_error=0;
  if(result.success) {
   ++stats.success; stats.fitness+=result.fitness; Eigen::Matrix4d reference_relative=frames[i-1].reference.inverse()*frames[i].reference;
   Eigen::Matrix4d error=reference_relative.inverse()*result.transform; trans_error=error.block<3,1>(0,3).norm(); rot_error=rotation_angle(error.block<3,3>(0,0)); rpe2+=trans_error*trans_error; rot2+=rot_error*rot_error; ++rpe_n;
   t=Clock::now(); if(o.mode=="individual") {++segment; pose=result.transform; origin=frames[i-1].reference;} else pose=pose*result.transform; stats.accumulation+=elapsed(t);
   if(o.initial=="previous") guess=result.transform; else guess.setIdentity();
  } else {++segment; pose.setIdentity(); origin=frames[i].reference; guess.setIdentity();}
  if(write) {
   pairs<<i-1<<','<<i<<','<<frames[i-1].timestamp<<','<<frames[i].timestamp<<','<<o.sensor<<','<<dt<<','<<result.success<<",\""<<result.reason<<"\","<<segment<<',';
   if(result.success) {pairs<<result.fitness<<','<<trans_error<<','<<rot_error; matrix(pairs,result.transform);} else {pairs<<"NA,NA,NA"; missing_matrix(pairs);} pairs<<'\n';
   metrics<<i-1<<','<<i<<','<<dt<<','<<result.success<<",\""<<result.reason<<"\","<<target->size()<<','<<source->size()<<','<<filtered_target->size()<<','<<filtered_source->size()<<",NA,NA,"; if(std::isfinite(result.fitness)) metrics<<result.fitness; else metrics<<"NA"; metrics<<'\n';
   write_frame(i,result.success);
   if(vis) vis->pair(i,frames[i].timestamp,segment,*source,*target,result,pose,origin.inverse()*frames[i].reference);
  }
  target=source; filtered_target=filtered_source;
 }
 if(write) {auto summary=output(o.output/("GICP_"+o.sensor+"_evaluation.csv")); summary<<"ate_translation_rmse,rpe_translation_rmse,rpe_rotation_rmse_rad,success_rate\n"; if(ate_n) summary<<std::sqrt(ate2/ate_n); else summary<<"NA"; summary<<','; if(rpe_n) summary<<std::sqrt(rpe2/rpe_n)<<','<<std::sqrt(rot2/rpe_n); else summary<<"NA,NA"; summary<<','<<(stats.pairs?double(stats.success)/stats.pairs:0)<<'\n';}
 stats.total=elapsed(total); return stats;
}
}
int main(int argc,char** argv) {try {
 Options o=parse(argc,argv); auto frames=load_dataset(o); if(o.end==-1) o.end=int(frames.size())-1; if(o.start>=int(frames.size()) || o.end>=int(frames.size()) || o.end<o.start) throw std::runtime_error("Invalid inclusive frame range"); std::filesystem::create_directories(o.output);
 if(!o.benchmark) {auto s=run(o,frames,true); std::cout<<"Pairs: "<<s.pairs<<", successful: "<<s.success<<"\n";}
 else {auto file=output(o.output/("GICP_"+o.sensor+"_benchmark.csv")); file<<"run,total_s,load_s,preprocess_s,registration_s,accumulation_s,pairs,success,failed,success_rate,average_fitness\n"; Stats sum; double mean_fitness=0; int fitness_runs=0;
  for(int i=0;i<o.runs;++i) {auto s=run(o,frames,false); file<<i+1<<','<<s.total<<','<<s.loading<<','<<s.preprocessing<<','<<s.registration<<','<<s.accumulation<<','<<s.pairs<<','<<s.success<<','<<s.pairs-s.success<<','<<(s.pairs?double(s.success)/s.pairs:0)<<','; if(s.success) file<<s.fitness/s.success; else file<<"NA"; file<<'\n'; sum.total+=s.total; sum.loading+=s.loading; sum.preprocessing+=s.preprocessing; sum.registration+=s.registration; sum.accumulation+=s.accumulation; sum.pairs+=s.pairs; sum.success+=s.success; if(s.success) {mean_fitness+=s.fitness/s.success; ++fitness_runs;} }
  file<<"mean,"<<sum.total/o.runs<<','<<sum.loading/o.runs<<','<<sum.preprocessing/o.runs<<','<<sum.registration/o.runs<<','<<sum.accumulation/o.runs<<','<<double(sum.pairs)/o.runs<<','<<double(sum.success)/o.runs<<','<<double(sum.pairs-sum.success)/o.runs<<','<<(sum.pairs?double(sum.success)/sum.pairs:0)<<','; if(fitness_runs==o.runs) file<<mean_fitness/o.runs; else file<<"NA"; file<<'\n'; }
 return 0;
 } catch(const std::exception& e) {std::cerr<<"Error: "<<e.what()<<'\n'; return 1;}}
