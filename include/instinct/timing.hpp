#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace instinct {
using Ns = std::int64_t;
constexpr Ns ms = 1000000;
constexpr double sec = 1e9;

struct ScanPlan {
  Ns output_stamp;
  double span;
  bool deskew;
};

// Relative beam timings are independent of the pause between rotations.
inline std::optional<ScanPlan> plan(Ns stamp, bool last_ray, std::size_t count,
                                    double increment, bool rotate) {
  if (stamp <= 0 || count < 2 || !std::isfinite(increment) || increment < 0)
    return {};
  const double span = (count - 1) * increment;
  if (span >= 1.0 || (last_ray && span == 0)) return {};
  const Ns first = stamp - (last_ray ? std::llround(span * sec) : 0);
  if (first <= 0) return {};
  if (rotate && span > 0)
    return ScanPlan{first + std::llround(span * sec / 2), span, true};
  return ScanPlan{first, span, false};
}

inline double angle_offset(std::size_t beam, std::size_t count, double wz, double span) {
  return wz * (double(beam) / (count - 1) - .5) * span;
}

inline bool usable_rate(Ns stamp, Ns imu_stamp, double wz, double arrival_age) {
  return stamp > 0 && imu_stamp > 0 && std::abs(stamp - imu_stamp) <= 100 * ms &&
         arrival_age >= 0 && arrival_age <= .25 && std::isfinite(wz) &&
         std::abs(wz) > .03 && std::abs(wz) <= 3.5;
}
}  // namespace instinct
