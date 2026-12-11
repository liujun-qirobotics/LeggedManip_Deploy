#pragma once
#include <array>
#include <cstdint>
namespace teleop {
// Canonical names follow Unitree's R1/L1, R2/L2 and A/B/X/Y labels.
enum class Button : std::uint8_t { R1,L1,Start,Select,R2,L2,F1,F2,A,B,X,Y,Up,Right,Down,Left,Count };
struct RemoteState {
 float lx{},ly{},rx{},ry{},l2{}; // [-1,1], except l2 [0,1]; positive y = forward
 std::array<bool,static_cast<std::size_t>(Button::Count)> buttons{};
 bool connected{false};
 bool pressed(Button b) const {return buttons[static_cast<std::size_t>(b)];}
};
}
