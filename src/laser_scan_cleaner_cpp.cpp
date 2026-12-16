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
    declare_parameter<bool>("enable_deskew", true);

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
    if (!std::isfinite(wz)) {
      return;
    }
    std::lock_guard<std::mutex> lk(imu_mtx_);
    imu_wz_ = wz;
    imu_mono_ = mono_now();
  }

  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    const size_t n = msg->ranges.size();
    if (n < 5 || std::abs(msg->angle_increment) < 1e-6) {
      return;
    }

    if (!has_canonical_) {
      canonical_n_ = n;
      canonical_angle_min_ = msg->angle_min;
      canonical_angle_max_ = msg->angle_max;
      canonical_angle_inc_ = msg->angle_increment;
      has_canonical_ = true;
      RCLCPP_INFO(get_logger(), "Locked canonical scan grid: N=%zu, inc=%.6f rad",
                  canonical_n_, canonical_angle_inc_);
    }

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
      const size_t prev = (i == 0) ? (n - 1) : (i - 1);
      const size_t next = (i + 1) % n;
      if (is_jump(i, prev) && is_jump(i, next)) {
        drop[i] = true;
        continue;
      }
      if (i + 1 < n && std::isfinite(clean[i + 1]) && !is_jump(i, i + 1)) {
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

    // 3. IMU rotational deskew + canonical fixed-size resampling (eliminates slam_toolbox beam count drops)
    double wz = 0.0;
    bool imu_fresh = false;
    {
      std::lock_guard<std::mutex> lk(imu_mtx_);
      imu_fresh = (imu_mono_ > 0.0) && ((mono_now() - imu_mono_) < 0.25);
      wz = imu_wz_;
    }

    const bool apply_deskew = enable_deskew_ && imu_fresh && std::abs(wz) > 0.03;
    const double scan_dur = (msg->scan_time > 0.005f && msg->scan_time < 1.0f)
                                ? static_cast<double>(msg->scan_time)
                                : 0.10;
    const double span = static_cast<double>(canonical_n_ - 1) * static_cast<double>(canonical_angle_inc_);
    const bool full_circle = std::abs(span) > (1.85 * M_PI);

    std::vector<float> final_ranges;
    if (!apply_deskew && n == canonical_n_ &&
        std::abs(msg->angle_min - canonical_angle_min_) < 1e-5 &&
        std::abs(msg->angle_increment - canonical_angle_inc_) < 1e-6) {
      final_ranges = std::move(clean);
    } else {
      final_ranges.assign(canonical_n_, qnan);
      for (size_t i = 0; i < n; ++i) {
        const float r = clean[i];
        if (!std::isfinite(r)) {
          continue;
        }
        double angle = static_cast<double>(msg->angle_min) + static_cast<double>(i) * d_theta;
        if (apply_deskew) {
          const double frac = static_cast<double>(i) / static_cast<double>(n - 1);
          angle += wz * (frac - 0.5) * scan_dur;
        }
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
    // ---------------------------------------------------------------------
    // Step2 修复：把输出时间戳归到「扫描中点」
    //
    // 原因 1（语义正确性）：
    //   上面的 deskew 已把每一束按 (frac - 0.5) * wz * scan_dur 补偿到扫描中点，
    //   但帧时间戳仍沿用扫描起始时刻，位姿补偿与时间基准不自洽。
    //
    // 原因 2（修复 slam_toolbox 丢帧）：
    //   实测 scan 到达瞬间，其 stamp 常比最新 odom->base_footprint TF 新 2~20ms，
    //   slam_toolbox 的 tf2 MessageFilter 查询 odom->laser 时判为
    //   "extrapolation into the future" 并丢弃整帧，导致 /map 永不产出。
    //   把 stamp 前移半个扫描周期（10Hz 时 50ms）后，scan 稳定落在 TF 已覆盖区间。
    //
    // 影响：单线 10Hz 雷达，半周期 50ms；建图速度 0.1m/s 时对应位移 5mm，可忽略。
    // ---------------------------------------------------------------------
    if (std::isfinite(scan_dur) && scan_dur > 0.005 && scan_dur < 1.0) {
      const rclcpp::Time t_in(msg->header.stamp);
      out.header.stamp =
          (t_in - rclcpp::Duration::from_seconds(scan_dur * 0.5))
              .operator builtin_interfaces::msg::Time();
    }
    out.angle_min = canonical_angle_min_;
    out.angle_max = canonical_angle_max_;
    out.angle_increment = canonical_angle_inc_;
    out.time_increment = msg->time_increment;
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
  bool enable_deskew_{true};

  bool has_canonical_{false};
  size_t canonical_n_{0};
  float canonical_angle_min_{0.0f};
  float canonical_angle_max_{0.0f};
  float canonical_angle_inc_{0.0f};

  std::mutex imu_mtx_;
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