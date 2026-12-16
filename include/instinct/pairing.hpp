#pragma once
#include "timing.hpp"
#include <deque>
#include <utility>

namespace instinct {
struct Pose { double x, y, yaw; };
struct Sample { Ns stamp; Pose pose; };
struct Estimate { Ns stamp; Pose pose, velocity; };
inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline Pose rotate(Pose p, double a) {
  return {std::cos(a)*p.x - std::sin(a)*p.y, std::sin(a)*p.x + std::cos(a)*p.y, p.yaw};
}
inline std::optional<double> heading(double x, double y, double z, double w) {
  const double norm = x*x + y*y + z*z + w*w;
  if (!(norm >= .95 && norm <= 1.05)) return {};
  return std::atan2(2*(w*z + x*y), norm - 2*(y*y + z*z));
}

// Match a base pose to bracketing IMU orientations. All times are nanoseconds.
// A gap invalidates the segment. No timer extrapolation or command inputs.
class Pairing {
  using Orientation = std::pair<Ns, double>;
  std::deque<Orientation> imu_;
  std::optional<Sample> pending_, anchor_;
  double yaw_ = 0;
  Pose integrated_{};
  Ns last_pose_ = 0, last_output_ = 0, last_now_ = 0;
  bool fault_ = false;
  const char *state_ = "waiting";

  static bool fresh(Ns stamp, Ns now, Ns limit) {
    return stamp > 0 && now > 0 && stamp <= now + 10*ms && now - stamp <= limit;
  }
  std::optional<Estimate> reject(const char *reason) {
    state_ = reason;
    return {};
  }
  std::optional<Estimate> match(Ns now) {
    if (!pending_ || imu_.size() < 2 || pending_->stamp > imu_.back().first)
      return reject("waiting_pair");
    const Sample s = *pending_;
    pending_.reset();
    while (imu_.size() > 2 && imu_[1].first <= s.stamp) imu_.pop_front();
    const auto [t0,a] = imu_[0];
    const auto [t1,b] = imu_[1];
    const double gap = (t1-t0)/sec;
    if (s.stamp < t0 || s.stamp > t1 || t1-t0 > 80*ms ||
        !fresh(s.stamp,now,350*ms) || !fresh(t0,now,300*ms) ||
        std::abs(wrap(b-a)) > gap*3.5 + .015) return reject("invalid_bracket");
    const double yaw = wrap(a + wrap(b-a)*double(s.stamp-t0)/(t1-t0));
    if (!anchor_ || (!last_output_ && s.stamp-anchor_->stamp > 350*ms)) {
      anchor_ = s;
      yaw_ = yaw;
      return reject("origin");
    }
    const auto &prev = anchor_->pose;
    const double dt = (s.stamp-anchor_->stamp)/sec;
    const Pose delta = rotate({s.pose.x-prev.x, s.pose.y-prev.y, wrap(yaw-yaw_)}, -prev.yaw);
    if (dt < .01 || dt > .35 || std::hypot(delta.x,delta.y) > dt ||
        std::abs(wrap(s.pose.yaw-prev.yaw)) > dt*3.5 || std::abs(delta.yaw) > dt*3.5)
      return reject("outlier");
    const auto step = rotate(delta, integrated_.yaw);
    integrated_ = {integrated_.x+step.x, integrated_.y+step.y, wrap(integrated_.yaw+delta.yaw)};
    anchor_ = s;
    yaw_ = yaw;
    last_output_ = s.stamp;
    state_ = "paired";
    return Estimate{s.stamp,integrated_,{delta.x/dt,delta.y/dt,delta.yaw/dt}};
  }

 public:
  const char *state() const { return state_; }
  bool active() const { return !fault_ && last_output_ > 0; }
  bool check(Ns now) {
    if (fault_) return false;
    if (last_now_ && now < last_now_ - 10*ms) return fail("clock_reset");
    last_now_ = now;
    if (last_output_ && (now-last_output_ > 350*ms || now-imu_.back().first > 300*ms))
      return fail("expired");
    return true;
  }
  bool fail(const char *cause) {
    fault_ = true;
    state_ = cause;
    return false;
  }
  std::optional<Estimate> imu(Ns t, double yaw, Ns now) {
    if (!check(now)) return {};
    if (!fresh(t,now,300*ms) || !std::isfinite(yaw) || (!imu_.empty() && t<=imu_.back().first))
      return reject("invalid_imu");
    imu_.emplace_back(t,yaw);
    if (imu_.size()>256) imu_.pop_front();
    if (!pending_) return {};
    return match(now);
  }
  std::optional<Estimate> pose(Ns t, Pose p, Ns now) {
    if (!check(now)) return {};
    if (!fresh(t,now,350*ms) || t<=last_pose_ || !std::isfinite(p.x) ||
        !std::isfinite(p.y) || !std::isfinite(p.yaw)) return reject("invalid_pose");
    last_pose_ = t;
    pending_ = Sample{t,p};
    return match(now);
  }
};
}  // namespace instinct
