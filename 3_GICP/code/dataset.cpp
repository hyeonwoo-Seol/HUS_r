#include "gicp.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace gicp {
namespace {
std::vector<std::string> fields(std::string line) {
 std::vector<std::string> out; std::stringstream s(line); std::string v;
 while (std::getline(s,v,',')) { auto a=v.find_first_not_of(" \t\r"); auto b=v.find_last_not_of(" \t\r"); out.push_back(a==std::string::npos?"":v.substr(a,b-a+1)); }
 return out;
}
std::ifstream open(const std::filesystem::path& path) { std::ifstream f(path); if(!f) throw std::runtime_error("Cannot open " + path.string()); return f; }
}
std::vector<Frame> load_dataset(const Options& o) {
 using Key=std::pair<std::string,std::int64_t>;
 std::map<Key,Eigen::Matrix4d> poses; std::string line;
 auto trajectory=open(o.dataset/"trajectories.txt");
 while(std::getline(trajectory,line)) {
  if(line.find_first_not_of(" \t\r")==std::string::npos || line[line.find_first_not_of(" \t\r")]=='#') continue;
  auto f=fields(line); if(f.size()!=9) throw std::runtime_error("Invalid trajectory record: "+line);
  auto timestamp=std::stoll(f[0]); Eigen::Quaterniond q(std::stod(f[2]),std::stod(f[3]),std::stod(f[4]),std::stod(f[5]));
  Eigen::Vector3d t(std::stod(f[6]),std::stod(f[7]),std::stod(f[8]));
  if(!q.coeffs().allFinite() || q.norm()<1e-12 || !t.allFinite()) throw std::runtime_error("Invalid reference pose");
  Eigen::Matrix4d sw=Eigen::Matrix4d::Identity(); sw.block<3,3>(0,0)=q.normalized().toRotationMatrix(); sw.block<3,1>(0,3)=t;
  if(!poses.emplace(Key{f[1],timestamp},sw.inverse()).second) throw std::runtime_error("Duplicate reference pose");
 }
 std::map<Key,std::filesystem::path> records; auto input=open(o.dataset/"records_lidar.txt");
 while(std::getline(input,line)) {
  if(line.find_first_not_of(" \t\r")==std::string::npos || line[line.find_first_not_of(" \t\r")]=='#') continue;
  auto f=fields(line); if(f.size()!=3) throw std::runtime_error("Invalid LiDAR record: "+line);
  Key key{f[1],std::stoll(f[0])}; std::filesystem::path relative=f[2];
  if(relative.is_absolute() || std::find(relative.begin(),relative.end(),"..")!=relative.end()) throw std::runtime_error("Invalid point cloud path");
  if(!records.emplace(key,o.dataset/"records_data"/relative).second) throw std::runtime_error("Duplicate LiDAR record");
 }
 std::vector<Frame> frames;
 for(const auto& [key,path]:records) if(key.first==o.sensor) {
  if(!std::filesystem::is_regular_file(path)) throw std::runtime_error("Missing point cloud: "+path.string());
  auto it=poses.find(key); if(it==poses.end()) throw std::runtime_error("Missing reference pose for "+std::to_string(key.second));
  frames.push_back({key.second,path,it->second});
 }
 if(frames.empty()) throw std::runtime_error("No records for sensor "+o.sensor);
 return frames;
}
}
