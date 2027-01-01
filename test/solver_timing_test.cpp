/* SPDX-License-Identifier: MIT */
#include <wolf_wbid/core/solver_timing.h>

#include <stdexcept>

int main()
{
  using namespace std::chrono_literals;
  wolf_wbid::SolverTiming timing;
  timing.record(73us, 0.001);
  timing.record(1010us, 0.001);
  timing.record(30000us, 0.001);
  if (timing.samples() != 3 || timing.deadlineMisses() != 2 ||
      timing.percentileUpperMicroseconds(50) != 1020 ||
      timing.percentileUpperMicroseconds(99) != 30000 ||
      timing.maximumMicroseconds() != 30000)
    throw std::runtime_error("Solver timing histogram must retain bounded quantiles and the exact peak");
}
