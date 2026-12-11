#pragma once
#include <array>
#include <string>
namespace simulation {
struct Config {
 std::string scene;
 double timestep{.005}; long max_steps{400000}, max_ticks{100000}; bool viewer{true}, override_base{false};
 std::array<double,3> base_position{0,0,.35}; std::array<double,4> base_quaternion{1,0,0,0};
 std::array<float,7> initial_ee_pose{.45f,0,.578f,1,0,0,0};
 std::array<float,18> stand_pose{0,.67f,-1.3f,0,.67f,-1.3f,0,.67f,-1.3f,0,.67f,-1.3f,0,0,0,0,0,0};
 std::array<float,18> lie_pose{-.35f,1.36f,-2.65f,.35f,1.36f,-2.65f,-.5f,1.36f,-2.65f,.5f,1.36f,-2.65f,0,0,0,0,0,0};
 double transition_seconds{2}, transition_timeout_seconds{10}; float stand_leg_kp{60}, stand_leg_kd{5};
 double brake_settle_seconds{.5}, stable_seconds{.5};float joint_tolerance{.15f},stand_abduction_tolerance{.22f},wbc_calf_tolerance{.18f},minimum_up_z{.90f},max_angular_speed{.5f};
 float gripper_open{.03f}, gripper_close{-.006f}, gripper_speed{.035f}, gripper_kp{180}, gripper_kd{5}, gripper_max_effort{4};
 static Config Load(const std::string& path);
};
}
