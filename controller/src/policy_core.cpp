#include "go2_piper/policy_core.hpp"
#include <onnxruntime_cxx_api.h>
#include <yaml-cpp/yaml.h>
#include <openssl/evp.h>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace go2_piper {
namespace {
std::string sha256(const std::string& path) {
 std::ifstream f(path, std::ios::binary); if(!f) throw std::runtime_error("cannot open model for hash");
 std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(),EVP_MD_CTX_free);
 if(!ctx || EVP_DigestInit_ex(ctx.get(),EVP_sha256(),nullptr)!=1) throw std::runtime_error("hash initialization failed");
 std::array<char,65536> buf{}; while(f) {f.read(buf.data(),buf.size()); auto n=f.gcount(); if(n>0 && EVP_DigestUpdate(ctx.get(),buf.data(),static_cast<size_t>(n))!=1) throw std::runtime_error("hash update failed");}
 if(f.bad()) throw std::runtime_error("model hash read failed");
 unsigned char digest[EVP_MAX_MD_SIZE]; unsigned int size=0; if(EVP_DigestFinal_ex(ctx.get(),digest,&size)!=1 || size!=32) throw std::runtime_error("hash finalization failed");
 std::ostringstream out; out<<std::hex<<std::setfill('0'); for(unsigned i=0;i<size;++i) out<<std::setw(2)<<static_cast<unsigned>(digest[i]); return out.str();
}
template <typename T> void finite(const T& xs) { for (float x:xs) if (!std::isfinite(x)) throw std::runtime_error("non-finite input"); }
float positive(const YAML::Node& n, const char* name) { float v=n.as<float>(); if (!std::isfinite(v)||v<=0) throw std::runtime_error(std::string("invalid ")+name); return v; }
JointVector array18(const YAML::Node& n) { if (!n.IsSequence() || n.size()!=18) throw std::runtime_error("expected array of 18"); JointVector out{}; for (size_t i=0;i<18;++i) out[i]=n[i].as<float>(); finite(out); return out; }
template <std::size_t N, std::size_t M> void append(std::array<float,N>& history,const std::array<float,M>& values) { static_assert(N>=M); std::move(history.begin()+M,history.end(),history.begin()); std::copy(values.begin(),values.end(),history.end()-M); }
}
PolicyConfig PolicyConfig::Load(const std::string& path) {
 auto y=YAML::LoadFile(path); if(y["schema_version"].as<int>()!=1) throw std::runtime_error("unsupported config schema");
 auto p=y["policy"], o=y["observation"], c=y["control"];
 if(p["num_observations"].as<int>()!=210||p["num_actions"].as<int>()!=18||p["history_length"].as<int>()!=3) throw std::runtime_error("unsupported policy dimensions");
 PolicyConfig r; r.model=(std::filesystem::path(path).parent_path()/p["model"].as<std::string>()).lexically_normal().string();
 if(!std::filesystem::is_regular_file(r.model)) throw std::runtime_error("model not found: "+r.model);
 auto manifest=YAML::LoadFile((std::filesystem::path(path).parent_path()/"manifest.yaml").string());
 auto expected=manifest["onnx_sha256"].as<std::string>();
 if(expected.size()!=64 || sha256(r.model)!=expected) throw std::runtime_error("model SHA-256 does not match manifest");
 r.dt=positive(p["dt"],"dt"); r.obs_clip=positive(p["observation_clip"],"observation clip"); r.action_clip=positive(p["action_clip"],"action clip");
 r.ang_scale=positive(o["base_ang_vel_scale"],"angular scale"); r.vel_scale=positive(o["joint_vel_scale"],"velocity scale");
 r.defaults=array18(c["default_joint_pos"]); r.scale=array18(c["action_scale"]); r.kp=array18(c["kp"]); r.kd=array18(c["kd"]);
 for(int i=0;i<18;++i) if(r.scale[i]<=0||r.kp[i]<0||r.kd[i]<0) throw std::runtime_error("invalid control parameters");
 return r;
}
void ObservationBuilder::Reset() { omega_.fill(0); gravity_.fill(0); velocity_.fill(0); q_.fill(0); dq_.fill(0); action_.fill(0); pose_.fill(0); }
Observation ObservationBuilder::Build(const RobotState& s,const UserCommand& c,const JointVector& previous) {
 if(!s.leg_valid||!s.arm_valid||!s.imu_valid||!c.velocity_valid||!c.ee_pose_valid) throw std::runtime_error("invalid state or command");
 finite(s.q); finite(s.dq); finite(s.quat_wxyz); finite(s.gyro_body); finite(c.velocity); finite(c.ee_pose); finite(previous);
 auto [w,x,y,z]=s.quat_wxyz; float norm=w*w+x*x+y*y+z*z; if(std::abs(norm-1.0f)>0.01f) throw std::runtime_error("invalid quaternion");
 float pose_norm=0; for(int i=3;i<7;++i) pose_norm+=c.ee_pose[i]*c.ee_pose[i];
 if(!std::isfinite(pose_norm) || std::abs(pose_norm-1.0f)>0.01f) throw std::runtime_error("invalid end-effector quaternion");
 std::array<float,3> omega{}, g{2*(-z*x+w*y),-2*(z*y+w*x),1-2*(w*w+z*z)};
 JointVector q{},dq{}; for(int i=0;i<3;++i) omega[i]=s.gyro_body[i]*config_.ang_scale;
 for(int i=0;i<18;++i) {q[i]=s.q[i]-config_.defaults[i]; dq[i]=s.dq[i]*config_.vel_scale;}
 finite(omega); finite(g); finite(q); finite(dq);
 append(omega_,omega); append(gravity_,g); append(q_,q); append(dq_,dq); append(action_,previous); append(velocity_,c.velocity); append(pose_,c.ee_pose);
 Observation out{}; auto pos=out.begin(); auto copy=[&](const auto& v){pos=std::copy(v.begin(),v.end(),pos);};
 copy(omega_); copy(gravity_); copy(q_); copy(dq_); copy(action_); copy(velocity_); copy(pose_);
 for(auto& v:out) v=std::clamp(v,-config_.obs_clip,config_.obs_clip); return out;
}
struct PolicyRunner::Impl {
 Ort::Env env{ORT_LOGGING_LEVEL_WARNING,"go2_piper"}; Ort::SessionOptions options; Ort::Session session{nullptr}; std::string in,out;
 explicit Impl(const PolicyConfig& c) { options.SetIntraOpNumThreads(1); options.SetInterOpNumThreads(1); session=Ort::Session(env,c.model.c_str(),options);
  if(session.GetInputCount()!=1||session.GetOutputCount()!=1) throw std::runtime_error("expected one input and output");
  auto it=session.GetInputTypeInfo(0),ot=session.GetOutputTypeInfo(0); auto i=it.GetTensorTypeAndShapeInfo(),o=ot.GetTensorTypeAndShapeInfo();
  if(i.GetElementType()!=ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT||o.GetElementType()!=ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT||i.GetShape()!=std::vector<int64_t>{1,210}||o.GetShape()!=std::vector<int64_t>{1,18}) throw std::runtime_error("model shape or type mismatch");
  Ort::AllocatorWithDefaultOptions a; auto inname=session.GetInputNameAllocated(0,a),outname=session.GetOutputNameAllocated(0,a); in=inname.get(); out=outname.get(); }
};
PolicyRunner::PolicyRunner(const PolicyConfig& c):impl_(std::make_unique<Impl>(c)){} PolicyRunner::~PolicyRunner()=default;
JointVector PolicyRunner::Infer(const Observation& input) { finite(input); auto memory=Ort::MemoryInfo::CreateCpu(OrtArenaAllocator,OrtMemTypeDefault); std::array<int64_t,2> shape{1,210};
 auto value=Ort::Value::CreateTensor<float>(memory,const_cast<float*>(input.data()),input.size(),shape.data(),shape.size()); const char* in[]={impl_->in.c_str()}, *out[]={impl_->out.c_str()};
 auto result=impl_->session.Run(Ort::RunOptions{nullptr},in,&value,1,out,1); JointVector a{}; std::copy_n(result[0].GetTensorData<float>(),18,a.begin()); finite(a); return a; }
ActionResult ProcessAction(const PolicyConfig& c,const JointVector& raw) { finite(raw); ActionResult r; for(int i=0;i<18;++i){r.clipped[i]=std::clamp(raw[i],-c.action_clip,c.action_clip);r.target[i]=c.defaults[i]+c.scale[i]*r.clipped[i];} finite(r.target); return r; }
}
