#pragma once
#include "teleop/remote_state.hpp"
#include <array>
#include <string>
namespace teleop {
enum class ModeRequest { None, Wbc, Hold, Lie, Stand };
struct MapperConfig {
 float deadzone{0.08f}, max_forward{0.2f}, max_lateral{0.2f}, max_yaw{0.2f};
 float arm_xy_rate{0.05f}, arm_z_rate{0.05f}, arm_layer_threshold{0.6f};
 float max_linear_accel{0.4f}, max_yaw_accel{0.4f};
 std::array<float,3> arm_rpy_rate{0.3f,0.3f,0.3f};
 std::array<float,3> arm_rpy_min{-0.5f,-0.5f,-0.5f}, arm_rpy_max{0.5f,0.5f,0.5f};
 std::array<int,4> axis_signs{1,1,1,1};
 std::array<float,3> arm_min{0.45f,-0.35f,0.1f}, arm_max{0.7f,0.35f,0.8f};
 Button modifier{Button::L1};
 std::array<Button,3> mode_buttons{Button::Y,Button::A,Button::X};
 static MapperConfig Load(const std::string& path);
};
struct MappedInput {ModeRequest mode{ModeRequest::None};std::array<float,3> velocity{},arm_rate{},arm_rpy_rate{};int gripper{};bool connected{},arm_layer{},orientation_layer{};};
class CommandMapper {
 public:
  explicit CommandMapper(MapperConfig config={}):config_(config){}
  MappedInput Update(const RemoteState& state);
 private:
  MapperConfig config_; bool armed_{}; int layer_{-1}; bool wait_neutral_{true}; std::array<bool,3> previous_{};
};
}
