#include "instinct/timing.hpp"
#include <stdexcept>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace {

inline double mono_now() {
  return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

class LaserScanCleanerCppNode : public rclcpp::Node {
 public:
  LaserScanCleanerCppNode() : Node("laser_scan_cleaner") {
    declare_parameter<std::string>("input_scan_topic", "/scan");
    declare_parameter<std::string>("output_scan_topic", "/scan_filtered");
    declare_parameter<std::string>("imu_topic", "/imu/data");
    declare_parameter<double>("min_range", 0.18);
    declare_parameter<double>("max_range", 8.0);
    declare_parameter<double>("speckle_jump_threshold", 0.18);
    declare_parameter<double>("shadow_angle_deg", 82.0);
    declare_parameter<bool>("enable_deskew", false);
    declare_parameter<std::string>("stamp_reference", "first");
    const auto ref = get_parameter("stamp_reference").as_string();
    if (ref != "first" && ref != "last") throw std::invalid_argument("stamp_reference");
    last_ray_ = ref == "last";

    const std::string in_topic = get_parameter("input_scan_topic").as_string();
    const std::string out_topic = get_parameter("output_scan_topic").as_string();
    const std::string imu_topic = get_parameter("imu_topic").as_string();
    min_range_ = static_cast<float>(std::max(0.05, get_parameter("min_range").as_double()));
    max_range_ = static_cast<float>(std::max(1.0, get_parameter("max_range").as_double()));
    speckle_jump_ = static_cast<float>(std::max(0.03, get_parameter("speckle_jump_threshold").as_double()));
    const double shadow_deg = std::clamp(get_parameter("shadow_angle_deg").as_double(), 45.0, 89.0);
    min_perp_rad_ = (90.0 - shadow_deg) * M_PI / 180.0;
    enable_deskew_ = get_parameter("enable_deskew").as_bool();

    auto sensor_qos = rclcpp::SensorDataQoS().keep_last(10);
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, sensor_qos,
        std::bind(&LaserScanCleanerCppNode::on_imu, this, std::placeholders::_1));
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
        in_topic, sensor_qos,
        std::bind(&LaserScanCleanerCppNode::on_scan, this, std::placeholders::_1));

    pub_scan_ = create_publisher<sensor_msgs::msg::LaserScan>(out_topic, rclcpp::QoS(10).reliable());

    RCLCPP_INFO(get_logger(),
                "laser_scan_cleaner_cpp started: %s -> %s (range [%.2f, %.2f]m, jump=%.2fm, deskew=%s)",
                in_topic.c_str(), out_topic.c_str(), min_range_, max_range_,
                speckle_jump_, enable_deskew_ ? "on" : "off");
  }

 private:
  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    const double wz = msg->angular_velocity.z;
    if (msg->header.stamp.sec < 0 || !std::isfinite(wz) || msg->angular_velocity_covariance[0] < 0) {
      std::lock_guard<std::mutex> lk(imu_mtx_);
      imu_stamp_ = 0;
      return;
    }
    std::lock_guard<std::mutex> lk(imu_mtx_);
    imu_stamp_ = rclcpp::Time(msg->header.stamp).nanoseconds();
    imu_wz_ = wz;
    imu_mono_ = mono_now();
  }

  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    const size_t n = msg->ranges.size();
    if (n < 5 || !std::isfinite(msg->angle_min) || !std::isfinite(msg->angle_max) ||
        !std::isfinite(msg->angle_increment) || !std::isfinite(msg->range_min) ||
        !std::isfinite(msg->range_max) || msg->range_max <= msg->range_min ||
        std::min(msg->range_max, max_range_) <= std::max(msg->range_min, min_range_) ||
        std::abs(msg->angle_min + (n-1)*double(msg->angle_increment) - msg->angle_max) >
            std::abs(msg->angle_increment)*1.1 ||
        std::abs(msg->angle_min)>32 || std::abs(msg->angle_max)>32 ||
        msg->header.stamp.sec < 0 || std::abs(msg->angle_increment) < 1e-6) {
      return;
    }

    const auto stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
    double wz;
    bool rotate;
    {
      std::lock_guard<std::mutex> lk(imu_mtx_);
      wz = imu_wz_;
      rotate = enable_deskew_ && instinct::usable_rate(stamp, imu_stamp_, wz, mono_now()-imu_mono_);
    }
    const auto timing = instinct::plan(stamp, last_ray_, n, msg->time_increment, rotate);
    if (!timing) return;
    const bool apply_deskew = timing->deskew;
    const double scan_dur = timing->span;
    if (!has_canonical_) {
      canonical_n_ = n;
      canonical_angle_min_ = msg->angle_min;
      canonical_angle_max_ = msg->angle_max;
      canonical_angle_inc_ = msg->angle_increment;
      has_canonical_ = true;
      RCLCPP_INFO(get_logger(), "Locked canonical scan grid: N=%zu, inc=%.6f rad",
                  canonical_n_, canonical_angle_inc_);
    }

    const bool same_grid = n == canonical_n_ &&
        std::abs(msg->angle_min - canonical_angle_min_) < 1e-5 &&
        std::abs(msg->angle_increment - canonical_angle_inc_) < 1e-6;
    // Do not publish per-beam times on a grid with different original beam indices.
    if (!apply_deskew && !same_grid) return;

    const float qnan = std::numeric_limits<float>::quiet_NaN();
    const float r_min = std::max(msg->range_min, min_range_);
    const float r_max = std::min(msg->range_max > 0.0f ? msg->range_max : max_range_, max_range_);

    std::vector<float> clean(n, qnan);
    for (size_t i = 0; i < n; ++i) {
      const float r = msg->ranges[i];
      if (std::isfinite(r) && r >= r_min && r <= r_max) {
        clean[i] = r;
      }
    }

    const bool circular = std::abs(n * double(msg->angle_increment) - 2*M_PI) < 1.5*std::abs(msg->angle_increment) ||
                          std::abs(n * double(msg->angle_increment) + 2*M_PI) < 1.5*std::abs(msg->angle_increment);
    // 1. Remove 1-beam and 2-beam isolated speckles
    std::vector<bool> drop(n, false);
    auto is_jump = [&](size_t a, size_t b) -> bool {
      if (!std::isfinite(clean[a]) || !std::isfinite(clean[b])) {
        return true;
      }
      return std::abs(clean[a] - clean[b]) > speckle_jump_;
    };

    for (size_t i = 0; i < n; ++i) {
      if (!std::isfinite(clean[i])) {
        continue;
      }
      if (!circular && (i == 0 || i + 1 == n)) continue;
      const size_t prev = (i == 0) ? (n - 1) : (i - 1);
      const size_t next = (i + 1) % n;
      if (is_jump(i, prev) && is_jump(i, next)) {
        drop[i] = true;
        continue;
      }
      if ((circular || i+2<n) && i + 1 < n && std::isfinite(clean[i + 1]) && !is_jump(i, i + 1)) {
        const size_t next2 = (i + 2) % n;
        if (is_jump(i, prev) && is_jump(i + 1, next2)) {
          drop[i] = true;
          drop[i + 1] = true;
        }
      }
    }

    // 2. Remove grazing-incidence mixed-pixel edge points
    const double d_theta = static_cast<double>(msg->angle_increment);
    if (std::abs(d_theta) < 0.2) {
      const double cos_dt = std::cos(d_theta);
      const double sin_dt = std::abs(std::sin(d_theta));
      for (size_t i = 0; i + 1 < n; ++i) {
        if (drop[i] || drop[i + 1]) {
          continue;
        }
        const float ra = clean[i];
        const float rb = clean[i + 1];
        if (!std::isfinite(ra) || !std::isfinite(rb)) {
          continue;
        }
        if (std::abs(ra - rb) <= 0.10f) {
          continue;
        }
        const double dx = static_cast<double>(rb) * cos_dt - static_cast<double>(ra);
        const double dy = static_cast<double>(rb) * sin_dt;
        const double phi = std::atan2(dy, std::abs(dx));
        if (phi < min_perp_rad_) {
          if (ra > rb) {
            drop[i] = true;
          } else {
            drop[i + 1] = true;
          }
        }
      }
    }

    for (size_t i = 0; i < n; ++i) {
      if (drop[i]) {
        clean[i] = qnan;
      }
    }

    // 3. IMU rotational deskew + canonical fixed-size resampling
    const bool full_circle = std::abs(canonical_n_*std::abs(double(canonical_angle_inc_)) - 2*M_PI) <
                             1.5*std::abs(canonical_angle_inc_);

    std::vector<float> final_ranges;
    if (!apply_deskew) {
      final_ranges = std::move(clean);
    } else {
      final_ranges.assign(canonical_n_, qnan);
      for (size_t i = 0; i < n; ++i) {
        const float r = clean[i];
        if (!std::isfinite(r)) {
          continue;
        }
        double angle = static_cast<double>(msg->angle_min) + static_cast<double>(i) * d_theta;
        angle += instinct::angle_offset(i, n, wz, scan_dur);
        long target_idx = std::lround(
            (angle - static_cast<double>(canonical_angle_min_)) /
            static_cast<double>(canonical_angle_inc_));
        if (full_circle) {
          const long mod_n = static_cast<long>(canonical_n_);
          target_idx = ((target_idx % mod_n) + mod_n) % mod_n;
        } else if (target_idx < 0 || target_idx >= static_cast<long>(canonical_n_)) {
          continue;
        }
        const size_t ti = static_cast<size_t>(target_idx);
        if (!std::isfinite(final_ranges[ti]) || r < final_ranges[ti]) {
          final_ranges[ti] = r;
        }
      }
    }

    sensor_msgs::msg::LaserScan out;
    out.header = msg->header;
    out.header.stamp = rclcpp::Time(timing->output_stamp);
    out.angle_min = canonical_angle_min_;
    out.angle_max = canonical_angle_max_;
    out.angle_increment = canonical_angle_inc_;
    out.time_increment = apply_deskew ? 0.0f : msg->time_increment;
    out.scan_time = msg->scan_time;
    out.range_min = r_min;
    out.range_max = r_max;
    out.ranges = std::move(final_ranges);
    pub_scan_->publish(out);
  }

  float min_range_{0.18f};
  float max_range_{8.0f};
  float speckle_jump_{0.18f};
  double min_perp_rad_{8.0 * M_PI / 180.0};
  bool enable_deskew_{false};

  bool has_canonical_{false};
  size_t canonical_n_{0};
  float canonical_angle_min_{0.0f};
  float canonical_angle_max_{0.0f};
  float canonical_angle_inc_{0.0f};

  std::mutex imu_mtx_;
  instinct::Ns imu_stamp_{0};
  bool last_ray_{false};
  double imu_wz_{0.0};
  double imu_mono_{-1.0};

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_scan_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LaserScanCleanerCppNode>());
  rclcpp::shutdown();
  return 0;
}
