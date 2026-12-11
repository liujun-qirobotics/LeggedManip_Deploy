#pragma once
#include "teleop/remote_state.hpp"
#include <unitree/idl/go2/WirelessController_.hpp>
namespace teleop {
// Pure conversion only: no subscription, control authority, or motor commands.
RemoteState DecodeUnitree(const unitree_go::msg::dds_::WirelessController_& message);
}
