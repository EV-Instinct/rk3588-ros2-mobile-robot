#include "instinct/pairing.hpp"

#include <chrono>
#include <limits>
#include <string>
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

using Odom = nav_msgs::msg::Odometry;
using Imu = sensor_msgs::msg::Imu;
using Report = diagnostic_msgs::msg::DiagnosticArray;
using namespace std::chrono_literals;

namespace {
instinct::Ns stamp(const std_msgs::msg::Header &h) {
  return h.stamp.sec < 0 ? 0 : rclcpp::Time(h.stamp).nanoseconds();
}

double yaw(const geometry_msgs::msg::Quaternion &q) {
  return instinct::heading(q.x,q.y,q.z,q.w).value_or(std::numeric_limits<double>::quiet_NaN());
}
}  // namespace

// Single-threaded callbacks. Only matched observations can publish odometry.
class Fusion : public rclcpp::Node {
 public:
  Fusion() : Node("instinct_odom_fusion") {
    const auto qos = rclcpp::SensorDataQoS().keep_last(32);
    out_ = create_publisher<Odom>("estimate", 10);
    status_ = create_publisher<Report>("diagnostics", 10);
    imu_ = create_subscription<Imu>("imu", qos, [this](Imu::SharedPtr m) {
      if (!wall_ok()) return;
      const auto angle = m->orientation_covariance[0] < 0 ?
        std::numeric_limits<double>::quiet_NaN() : yaw(m->orientation);
      emit(pair_.imu(stamp(m->header),angle,now().nanoseconds()));
    });
    lidar_ = create_subscription<Odom>("odom_lidar", qos, [this](Odom::SharedPtr m) {
      if (!wall_ok()) return;
      if (m->child_frame_id != "base_footprint" || m->header.frame_id.empty()) {
        pair_.fail("unexpected_frame");
        return;
      }
      if (frame_.empty()) frame_ = m->header.frame_id;
      if (frame_ != m->header.frame_id) {
        pair_.fail("frame_changed");
        return;
      }
      const auto &p = m->pose.pose;
      emit(pair_.pose(stamp(m->header),{p.position.x,p.position.y,yaw(p.orientation)},
                      now().nanoseconds()));
    });
    timer_ = create_wall_timer(100ms,[this] { report(); });
  }

 private:
  void emit(const std::optional<instinct::Estimate> &e) {
    if (!e) return;
    last_update_ = std::chrono::steady_clock::now();
    Odom msg;
    msg.header.stamp = rclcpp::Time(e->stamp);
    msg.header.frame_id = "odom_local";
    msg.child_frame_id = "base_footprint";
    msg.pose.pose.position.x = e->pose.x;
    msg.pose.pose.position.y = e->pose.y;
    msg.pose.pose.orientation.z = std::sin(e->pose.yaw/2);
    msg.pose.pose.orientation.w = std::cos(e->pose.yaw/2);
    msg.twist.twist.linear.x = e->velocity.x;
    msg.twist.twist.linear.y = e->velocity.y;
    msg.twist.twist.angular.z = e->velocity.yaw;
    // Placeholder variances for the bench. Unobserved axes carry high variance.
    for (int i : {0,7,14,21,28,35}) {
      msg.pose.covariance[i] = msg.twist.covariance[i] =
        (i==0 || i==7) ? .02 : (i==35 ? .01 : 1e6);
    }
    out_->publish(msg);
    report();
  }

  bool wall_ok() {
    if (pair_.active() && std::chrono::steady_clock::now()-last_update_ > 350ms)
      return pair_.fail("wall_timeout");
    return true;
  }

  void report() {
    const auto time = now();
    const bool ok = wall_ok() && pair_.check(time.nanoseconds());
    Report r;
    r.header.stamp = time;
    r.status.resize(1);
    auto &s = r.status.front();
    s.name = "instinct/localization";
    s.hardware_id = "offline";
    s.message = pair_.state();
    s.level = !ok ? s.ERROR : (s.message == "paired" ? s.OK : s.WARN);
    s.values.resize(1);
    s.values[0].key = "source";
    s.values[0].value = pair_.active() ? "lidar_pose+imu_yaw" : "none";
    status_->publish(r);
  }

  instinct::Pairing pair_;
  std::string frame_;
  std::chrono::steady_clock::time_point last_update_;
  rclcpp::Subscription<Imu>::SharedPtr imu_;
  rclcpp::Subscription<Odom>::SharedPtr lidar_;
  rclcpp::Publisher<Odom>::SharedPtr out_;
  rclcpp::Publisher<Report>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<Fusion>());
  rclcpp::shutdown();
  return 0;
}
