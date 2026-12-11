#include "go2_piper/policy_core.hpp"
#include "go2_piper/joint_order.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
template<std::size_t N> std::array<float,N> values(const YAML::Node& n) { if(!n.IsSequence()||n.size()!=N) throw std::runtime_error("invalid trace array"); std::array<float,N> a{}; for(std::size_t i=0;i<N;++i) a[i]=n[i].as<float>(); return a; }
template<std::size_t N> bool compare(const char* label, int tick, const std::array<float,N>& a, const std::array<float,N>& b, float& maxerr) {
 for(std::size_t i=0;i<N;++i) {float diff=std::abs(a[i]-b[i]); maxerr=std::max(maxerr,diff); if(!std::isfinite(diff)||diff>1e-5f+1e-4f*std::abs(b[i])) {std::cerr<<label<<" tick="<<tick<<" index="<<i<<" actual="<<a[i]<<" reference="<<b[i]<<" diff="<<diff<<'\n'; return false;}}
 return true;
}
int main(int argc,char** argv) {
 if(argc!=3) {std::cerr<<"Usage: replay_reference deploy.yaml trace.jsonl\n"; return 2;}
 try { auto config=go2_piper::PolicyConfig::Load(argv[1]); go2_piper::ObservationBuilder builder(config); go2_piper::PolicyRunner runner(config); go2_piper::JointVector previous{};
 std::ifstream f(argv[2]); if(!f) throw std::runtime_error("trace file unavailable"); std::string line; int count=0,inferred=0; float obsmax=0,rawmax=0,clipmax=0,targetmax=0;
 while(std::getline(f,line)) { auto row=YAML::Load(line); int tick=row["tick"].as<int>();
  if(row["reset"] && row["reset"].as<bool>()) {builder.Reset(); previous.fill(0);}
  go2_piper::RobotState s; s.q=go2_piper::LegacyRawToCanonical(values<18>(row["q"])); s.dq=go2_piper::LegacyRawToCanonical(values<18>(row["dq"])); s.quat_wxyz=values<4>(row["quat"]); s.gyro_body=values<3>(row["gyro"]); s.leg_valid=s.arm_valid=s.imu_valid=true;
  go2_piper::UserCommand u; u.velocity=values<3>(row["velocity"]); u.ee_pose=values<7>(row["pose"]); u.velocity_valid=u.ee_pose_valid=true;
  auto obs=builder.Build(s,u,previous); if(!compare("observation",tick,obs,values<210>(row["observation"]),obsmax)) return 1;
  go2_piper::JointVector raw{}; if(row["infer"].as<bool>()) {raw=runner.Infer(obs); ++inferred;}
  if(!compare("TorchScript vs ONNX",tick,raw,values<18>(row["raw_action"]),rawmax)) return 1;
  auto action=go2_piper::ProcessAction(config,raw); if(!compare("clipped",tick,action.clipped,values<18>(row["clipped_action"]),clipmax)) return 1;
  if(!compare("target",tick,go2_piper::CanonicalToLegacyRaw(action.target),values<18>(row["target_raw"]),targetmax)) return 1;
  previous=action.clipped; ++count;
 }
 if(count==0||inferred==0) throw std::runtime_error("trace missing policy inference");
 std::cout<<"Compared "<<count<<" ticks ("<<inferred<<" inference); max abs errors: obs="<<obsmax<<" raw="<<rawmax<<" clipped="<<clipmax<<" target="<<targetmax<<'\n';
 } catch(const std::exception& e) {std::cerr<<e.what()<<'\n'; return 1;}
}
