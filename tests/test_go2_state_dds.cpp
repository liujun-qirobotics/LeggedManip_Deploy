#include <unitree/idl/go2/LowState_.hpp>
#include <dds/dds.hpp>
#include <sys/wait.h>
#include <unistd.h>
#include <chrono>
#include <cstdio>
#include <thread>
int main() {
  char name[64]; std::snprintf(name, sizeof(name), "go2_lowstate_test_%ld", static_cast<long>(getpid()));
  pid_t child = fork(); if (child < 0) return 1;
  try {
    dds::domain::DomainParticipant participant(193);
    dds::topic::Topic<unitree_go::msg::dds_::LowState_> topic(participant, name);
    auto until = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    if (child == 0) {
      dds::pub::Publisher pub(participant);
      dds::pub::DataWriter<unitree_go::msg::dds_::LowState_> writer(pub, topic);
      unitree_go::msg::dds_::LowState_ state; state.tick(12345); state.motor_state()[0].q(0.75f);
      while (std::chrono::steady_clock::now() < until) { writer.write(state); std::this_thread::sleep_for(std::chrono::milliseconds(20)); }
      return 0;
    }
    dds::sub::Subscriber sub(participant);
    dds::sub::DataReader<unitree_go::msg::dds_::LowState_> reader(sub, topic);
    bool received = false;
    while (std::chrono::steady_clock::now() < until) {
      for (const auto& sample : reader.take()) {
        if (sample.info().valid() && sample.data().tick() == 12345 && sample.data().motor_state()[0].q() == 0.75f) received = true;
      }
      if (received) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    int status = 0; if (waitpid(child, &status, 0) < 0) return 2;
    return received && WIFEXITED(status) && WEXITSTATUS(status) == 0 ? 0 : 3;
  } catch (const std::exception& e) { std::fprintf(stderr, "DDS error: %s\n", e.what()); if (child > 0) waitpid(child, nullptr, 0); return 4; }
}
