#include "go2_piper/sample_guard.hpp"
#include <chrono>
using namespace std::chrono_literals;
int main() {
  using Guard = go2_piper::SampleGuard;
  Guard guard; auto t = Guard::Clock::time_point{} + 1s;
  if (guard.Accept(1, 1, t) || guard.IsFresh(t, 100ms)) return 1;
  guard.Reset(1);
  if (!guard.Accept(1, 7, t) || !guard.IsFresh(t + 99ms, 100ms)) return 2;
  if (guard.Accept(1, 7, t + 1ms) || guard.Accept(1, 6, t + 1ms)) return 3;
  if (guard.Accept(2, 8, t + 1ms) || guard.IsFresh(t + 100ms, 100ms)) return 4;
  if (!guard.Accept(1, 8, t + 101ms) || guard.IsFresh(t + 100ms, 100ms)) return 5;
  if (guard.Accept(1, 9, t + 100ms) || guard.IsFresh(t + 101ms, 0ms)) return 6;
  guard.Reset(2);
  if (guard.IsFresh(t + 102ms, 1s) || guard.Accept(1, 9, t + 102ms) || !guard.Accept(2, 0, t + 102ms)) return 7;
}
