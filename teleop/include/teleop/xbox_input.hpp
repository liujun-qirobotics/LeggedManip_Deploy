#pragma once
#include "teleop/remote_state.hpp"
#include <linux/joystick.h>
#include <string>
namespace teleop {
// Parsing is separated from device I/O so mappings can be tested without hardware.
struct XboxLayout {
 int lx{0},ly{1},lt{2},rx{3},ry{4},rt{5},dpad_x{6},dpad_y{7};
 int a{0},b{1},x{2},y{3},l1{4},r1{5},select{6},start{7};
 // Raw Linux joystick calibration: LX, LY, RX, RY; trigger order LT, RT.
 std::array<int,4> center{0,0,0,0}, minimum{-32767,-32767,-32767,-32767}, maximum{32767,32767,32767,32767};
 std::array<int,2> trigger_min{-32767,-32767}, trigger_max{32767,32767};
 static XboxLayout Load(const std::string& path);
};
class XboxDecoder {
 public:
  explicit XboxDecoder(XboxLayout layout={}):layout_(layout){}
  void Reset() noexcept;
  void Apply(const js_event& event) noexcept;
  const RemoteState& state() const noexcept {return state_;}
 private: XboxLayout layout_; RemoteState state_{};
};
class XboxInput {
 public:
  explicit XboxInput(const std::string& device, XboxLayout layout={});
  ~XboxInput();
  XboxInput(const XboxInput&)=delete; XboxInput& operator=(const XboxInput&)=delete;
  RemoteState Poll();
 private: int fd_{-1}; XboxDecoder decoder_;
};
}
