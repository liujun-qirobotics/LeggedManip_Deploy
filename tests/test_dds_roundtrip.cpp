#include "ArmState.h"
#include <dds/dds.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#include <chrono>
#include <cstdio>
#include <thread>

int main() {
  char topic_name[64]; std::snprintf(topic_name, sizeof(topic_name), "go2_piper_test_%ld", static_cast<long>(getpid()));
  const pid_t child = fork();
  if (child < 0) return 1;
  const bool publisher = child == 0;
  dds_entity_t participant = dds_create_participant(193, nullptr, nullptr);
  if (participant < 0) return 2;
  dds_entity_t topic = dds_create_topic(participant, &go2_piper_dds_ArmState_desc, topic_name, nullptr, nullptr);
  if (topic < 0) return 3;
  dds_entity_t endpoint = publisher ? dds_create_writer(participant, topic, nullptr, nullptr) : dds_create_reader(participant, topic, nullptr, nullptr);
  if (endpoint < 0) return 4;
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  bool received = false;
  go2_piper_dds_ArmState msg{};
  msg.protocol_version = 1; msg.sequence_number = 42; msg.q[2] = 1.25f; msg.q_valid[2] = true;
  while (std::chrono::steady_clock::now() < deadline) {
    if (publisher) { if (dds_write(endpoint, &msg) < 0) break; }
    else {
      go2_piper_dds_ArmState sample{}; void* samples[] = {&sample}; dds_sample_info_t info{};
      auto n = dds_take(endpoint, samples, &info, 1, 1);
      if (n < 0) break;
      if (n > 0 && info.valid_data && sample.protocol_version == 1 && sample.sequence_number == 42 && sample.q_valid[2] && sample.q[2] == 1.25f && !sample.tau_valid[2]) { received = true; break; }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  dds_delete(participant);
  if (publisher) return 0;
  int status = 0; if (waitpid(child, &status, 0) < 0) return 5;
  return received && WIFEXITED(status) && WEXITSTATUS(status) == 0 ? 0 : 6;
}
