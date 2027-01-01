/* SPDX-License-Identifier: MIT */
#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace wolf_wbid {

class SolverTiming {
public:
  using Clock = std::chrono::steady_clock;

  // Aggregate in bounded storage so profiling does not allocate per solve.
  void record(Clock::duration duration, double period_seconds)
  {
    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
    const auto bucket = std::min(static_cast<std::size_t>(elapsed / bucket_ns), buckets_.size() - 1);
    ++buckets_[bucket];
    ++samples_;
    peak_ns_ = std::max(peak_ns_, elapsed);
    if (std::chrono::duration<double>(duration).count() > period_seconds)
      ++deadline_misses_;
  }

  std::uint64_t samples() const { return samples_; }
  std::uint64_t deadlineMisses() const { return deadline_misses_; }
  double maximumMicroseconds() const { return peak_ns_ / 1000.0; }

  double percentileUpperMicroseconds(unsigned percentile) const
  {
    const auto rank = (samples_ * percentile + 99) / 100;
    std::uint64_t cumulative = 0;
    for (std::size_t bucket = 0; bucket + 1 < buckets_.size(); ++bucket) {
      cumulative += buckets_[bucket];
      if (cumulative >= rank)
        return std::min(maximumMicroseconds(), (bucket + 1) * bucket_ns / 1000.0);
    }
    return maximumMicroseconds();
  }

private:
  static constexpr std::int64_t bucket_ns = 10000;
  std::array<std::uint64_t, 2001> buckets_{};
  std::uint64_t samples_{0};
  std::uint64_t deadline_misses_{0};
  std::int64_t peak_ns_{0};
};

class ScopedSolverTiming {
public:
  ScopedSolverTiming(SolverTiming* timing, double period_seconds)
  : timing_(timing), period_seconds_(period_seconds),
    start_(timing ? SolverTiming::Clock::now() : SolverTiming::Clock::time_point{})
  {}

  ScopedSolverTiming(const ScopedSolverTiming&) = delete;
  ScopedSolverTiming& operator=(const ScopedSolverTiming&) = delete;

  ~ScopedSolverTiming()
  {
    if (timing_)
      timing_->record(SolverTiming::Clock::now() - start_, period_seconds_);
  }

private:
  SolverTiming* timing_;
  double period_seconds_;
  SolverTiming::Clock::time_point start_;
};

}  // namespace wolf_wbid
