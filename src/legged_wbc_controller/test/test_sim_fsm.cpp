#include "go2_piper/sim_fsm.hpp"
using namespace go2_piper;
int main() {
 SimFsm f; SimFsmInput i; i.feedback_valid=true; i.policy_ready=true; i.request_stand=true;
 f.Step(i); if(f.state()!=SimState::Passive) return 1;
 i.authorized=true; f.Step(i); if(f.state()!=SimState::StandUp) return 2;
 i.stand_ready=true; f.Step(i); if(f.state()!=SimState::ArmReady) return 3;
 i.arm_ready=true; f.Step(i); if(f.state()!=SimState::ArmReady) return 4;
 i.request_rl=true; f.Step(i); if(f.state()!=SimState::RLControl) return 5;
 i.request_hold=true; f.Step(i); if(f.state()!=SimState::Hold) return 6;
 i.request_hold=false; i.request_rl=false; i.request_lie=true; f.Step(i); if(f.state()!=SimState::LieDown) return 7;
 i.feedback_valid=false; f.Step(i); if(f.state()!=SimState::Fault) return 8;
 i.feedback_valid=true; f.Step(i); if(f.state()!=SimState::Fault) return 9;
 i.request_reset=true; f.Step(i); if(f.state()!=SimState::Passive) return 10;
 i.request_reset=false; i.request_stand=true; i.authorized=true; f.Step(i); if(f.state()!=SimState::StandUp) return 11;
 i.authorized=false; f.Step(i); if(f.state()!=SimState::Fault) return 12;
}
