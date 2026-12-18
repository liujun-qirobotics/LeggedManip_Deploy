#pragma once
namespace go2_piper {
enum class SimState { Passive, StandUp, ArmReady, RLControl, Hold, LieDown, Fault };
struct SimFsmInput {
 bool feedback_valid{}, policy_ready{}, authorized{}, request_stand{}, stand_ready{}, arm_ready{}, request_rl{};
 bool request_hold{}, request_lie{}, lie_complete{}, request_reset{}, fault{};
};
// Simulation state transitions only; hardware authorization and safety remain separate.
class SimFsm {
 public:
  SimState state() const noexcept {return state_;}
  bool Step(const SimFsmInput& in) noexcept {
    SimState next=state_;
    if(in.fault || (state_!=SimState::Passive && state_!=SimState::Fault && (!in.feedback_valid || !in.authorized))) next=SimState::Fault;
    else switch(state_) {
     case SimState::Passive: if(in.authorized&&in.feedback_valid&&in.request_stand) next=SimState::StandUp; break;
     case SimState::StandUp: if(in.stand_ready) next=SimState::ArmReady; break;
     case SimState::ArmReady: if(in.arm_ready&&in.policy_ready&&in.request_rl) next=SimState::RLControl; break;
     case SimState::RLControl: if(in.request_hold) next=SimState::Hold; break;
     case SimState::Hold: if(in.request_lie) next=SimState::LieDown; else if(in.authorized&&in.policy_ready&&in.request_rl) next=SimState::RLControl; break;
     case SimState::LieDown: if(in.lie_complete) next=SimState::Passive; break;
     case SimState::Fault: if(in.request_reset&&in.feedback_valid&&!in.fault) next=SimState::Passive; break;
    }
    bool changed=next!=state_; state_=next; return changed;
  }
 private: SimState state_{SimState::Passive};
};
}
