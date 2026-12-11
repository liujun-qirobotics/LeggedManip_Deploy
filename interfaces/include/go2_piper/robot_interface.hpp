#pragma once
#include "go2_piper/types.hpp"
namespace go2_piper {
// Implementations must enforce read-only operation and report failures.
class RobotInterface {
 public:
  virtual ~RobotInterface() = default;
  virtual bool Init() = 0;
  virtual bool ReadState(RobotState& state) = 0;
  virtual bool SendCommand(const RobotCommand& command) = 0;
  virtual bool RequestSafeStop() = 0;
};
}
