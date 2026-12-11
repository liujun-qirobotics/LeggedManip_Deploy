#include "go2_piper/policy_core.hpp"
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <unistd.h>
int main(int argc,char** argv) {
 if(argc!=2)return 1;
 namespace fs=std::filesystem;
 auto source=fs::absolute(argv[1]); auto dir=fs::temp_directory_path()/("go2-policy-hash-"+std::to_string(getpid()));
 if(!fs::create_directory(dir))return 2;
 int result=0;
 try {
  std::ifstream in(source); std::string text((std::istreambuf_iterator<char>(in)),{});
  auto at=text.find("policy.onnx"); if(at==std::string::npos) result=3;
  else {
   text.replace(at,11,(source.parent_path()/"policy.onnx").string());
   {std::ofstream f(dir/"deploy.yaml");f<<text;}
   {std::ofstream f(dir/"manifest.yaml");f<<"onnx_sha256: '"<<std::string(64,'0')<<"'\n";}
   try {go2_piper::PolicyConfig::Load((dir/"deploy.yaml").string());result=4;}
   catch(const std::exception& e) {if(std::string(e.what()).find("SHA-256")==std::string::npos) result=5;}
  }
 } catch(...) {result=6;}
 fs::remove_all(dir); return result;
}
