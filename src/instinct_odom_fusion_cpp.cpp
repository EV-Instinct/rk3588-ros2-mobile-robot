// step5_control_boundary 变更（相对 00_baseline）：
//   twist.covariance[0] 由固定值 0.02 改为承载 vel_source 枚举，供 smart_safety_guard
//   与导航闸门做单一退化判据。其余逻辑与 00_baseline 完全一致。
//
//   契约（跨语言，写入点即权威定义）：
//     0 = none    odom 与 cmd 都不新鲜，输出速度为 0
//     1 = encoder 真实轮速，可信
//     2 = cmd_vel 退化：开环指令积分，系统性高估位移
//   消费者必须把非整数取值（如旧版本的 0.02）当作"未知"，不得当作 0 处理。
//   选 0 而非 1 作为 none，是因为 covariance 数组未赋值时全为 0，
//   这样"未初始化"落在 fail-safe 一侧，与既有 pose.covariance[1]（IMU fresh）同向。
//
//   ！！语义借用警告 ！！
//   REP-147 规定 twist.covariance[0] 是 vx 的方差。本节点把它借用来承载枚举，
//   因此该字段在原语义上已失效（"encoder 正常"会被读成 vx 方差 = 1.0）。
//   - 禁止被 robot_localization / EKF / 任何按标准语义读协方差的节点消费；
//     若将来要接 ekf_node，必须先把 vel_source 迁到独立话题。
//   - 已知既存同类违规：pose.covariance[1] 承载 imu_fresh（见下方 contract 注释）。
//   - 之所以不新开一个 topic：micro-ROS 在 1.5 Mbaud UART + 静态内存池下，
//     新增第 3 个 ROS 实体有创建失败的风险，而失败现象比"没有该话题"隐蔽得多。
//     原子性（标志随它所描述的 odom 一起到达，无跨话题竞态）是附带好处，不是首因。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace {

inline double wrap_angle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

inline double yaw_from_quat(double x, double y, double z, double w) {
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}

inline void quat_from_yaw(double yaw, double& qx, double& qy, double& qz, double& qw) {
  const double half = 0.5 * yaw;
  qx = 0.0;
  qy = 0.0;
  qz = std::sin(half);
  qw = std::cos(half);
}

// vel_source 枚举，与 twist.covariance[0] 契约一一对应（见文件头）
constexpr double kVelSrcNone = 0.0;
constexpr double kVelSrcEncoder = 1.0;
constexpr double kVelSrcCmdVel = 2.0;

inline double vel_source_code(const std::string& source) {
  if (source == "encoder") return kVelSrcEncoder;
  if (source == "cmd_vel") return kVelSrcCmdVel;
  return kVelSrcNone;
}

}  // namespace

class OdomFusionCppNode : public rclcpp::Node {
 public:
  OdomFusionCppNode() : Node("instinct_odom_fusion") {
    declare_parameter<std::string>("odom_topic", "/odom");
    declare_parameter<std::string>("imu_topic", "/imu/data");
    declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    declare_parameter<std::string>("output_odom_topic", "/odom_fused");
    declare_parameter<std::string>("odom_frame", "odom");
    declare_parameter<std::string>("base_frame", "base_footprint");
    declare_parameter<double>("publish_rate", 30.0);
    declare_parameter<bool>("allow_cmd_vel_fallback", true);
    declare_parameter<double>("linear_scale_x", 1.0);
    declare_parameter<double>("linear_scale_y", 1.0);
    declare_parameter<double>("angular_scale_z", 1.0);
    declare_parameter<double>("gyro_bias_calib_sec", 1.5);
    declare_parameter<double>("zupt_wz_deadband", 0.018);

    const std::string odom_topic = get_parameter("odom_topic").as_string();
    const std::string imu_topic = get_parameter("imu_topic").as_string();
    const std::string cmd_topic = get_parameter("cmd_vel_topic").as_string();
    const std::string out_topic = get_parameter("output_odom_topic").as_string();
    odom_frame_ = get_parameter("odom_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    const double rate = std::max(10.0, get_parameter("publish_rate").as_double());
    allow_cmd_fallback_ = get_parameter("allow_cmd_vel_fallback").as_bool();
    linear_scale_x_ = get_parameter("linear_scale_x").as_double();
    linear_scale_y_ = get_parameter("linear_scale_y").as_double();
    angular_scale_z_ = get_parameter("angular_scale_z").as_double();
    gyro_bias_calib_sec_ = std::max(0.0, get_parameter("gyro_bias_calib_sec").as_double());
    zupt_wz_deadband_ = std::max(0.001, get_parameter("zupt_wz_deadband").as_double());

    auto sensor_qos = rclcpp::SensorDataQoS().keep_last(10);
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, sensor_qos,
        std::bind(&OdomFusionCppNode::on_odom, this, std::placeholders::_1));
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, sensor_qos,
        std::bind(&OdomFusionCppNode::on_imu, this, std::placeholders::_1));
    sub_cmd_ = create_subscription<geometry_msgs::msg::Twist>(
        cmd_topic, sensor_qos,
        std::bind(&OdomFusionCppNode::on_cmd_vel, this, std::placeholders::_1));

    pub_odom_ = create_publisher<nav_msgs::msg::Odometry>(out_topic, 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / rate));
    timer_ = create_wall_timer(period, std::bind(&OdomFusionCppNode::on_timer, this));

    RCLCPP_INFO(get_logger(),
                "instinct_odom_fusion_cpp started: (%s + %s + %s) -> %s & TF %s->%s @ %.0f Hz",
                odom_topic.c_str(), imu_topic.c_str(), cmd_topic.c_str(),
                out_topic.c_str(), odom_frame_.c_str(), base_frame_.c_str(), rate);

    // 补偿性缩放不是"普通参数"：它把上游的单位/标定 bug 变成了配置，
    // 正常参数描述现实，补偿参数替现实撒谎。危险在于它会形成隐藏状态：
    //   - scale 偏离 1.0 时，下游看 /odom_fused 会以为是正常的（掩盖了 raw 单位问题）；
    //   - 一旦上游单位后来被修正，scale 会按同一倍数**过度补偿**。
    //
    // 但 scale != 1.0 本身**是合法状态**：实测轮径与标称不同时，scale 本来就不该是 1.0
    // （轮胎磨损/标称误差量级在几个百分点）。若对它无条件告警，合法标定会让这条 WARN
    // 永久刷屏 -> 用户忽略 -> 功能被关掉，正是本项目已多次踩到的死法。
    //
    // 所以判据按**量级**分级，而不是按"是否等于 1.0"：
    //   这条 20% 线不是"合法 / bug"的分界，而是"**微调 vs 结构性改动**"的分界：
    //     微调（<=20%）：轮胎磨损、标称轮径误差、正常标定 —— 不需要人看；
    //     结构性改动（>20%）：2x（**轮径/半径写混，最常见的一种，也是这条线的第一个
    //       拦截目标**）、10x/100x/1000x（单位）、编码器 CPR 或减速比配错、
    //       甚至换了一对直径明显不同的轮子 —— 都值得有人看一眼。
    //   按这个语义，即使"换轮子导致 legit 偏差 23%"触发 WARN 也不算误报：
    //   23% 本来就该被复核，而不是被静默接受。这样这条线的边界不会因为
    //   "合法但偏离大"的情形而失效。
    {
      const double dev = std::max(
          std::max(std::abs(linear_scale_x_ - 1.0), std::abs(linear_scale_y_ - 1.0)),
          std::abs(angular_scale_z_ - 1.0));
      if (dev > 0.2) {
        RCLCPP_WARN(
            get_logger(),
            "scale deviates %.1f%% from 1.0: linear_x=%.6f linear_y=%.6f angular_z=%.6f. "
            "Deviations above 20%% are STRUCTURAL changes, not fine calibration: a 2x is "
            "usually wheel-diameter vs radius mixed up; 10x/100x/1000x is a unit error "
            "(e.g. mm vs m); other values can be encoder CPR or gear ratio misconfigured. "
            "Record the original raw unit and the factor in docs; when upstream is fixed, "
            "set these back to 1.0 or the robot will over-correct by the same factor. "
            "Note /odom_fused may look normal while raw /odom is still wrong.",
            dev * 100.0, linear_scale_x_, linear_scale_y_, angular_scale_z_);
      } else if (dev > 1e-9) {
        RCLCPP_INFO(get_logger(),
                    "scale calibrated away from 1.0 by %.1f%% (linear_x=%.6f linear_y=%.6f "
                    "angular_z=%.6f) - treated as normal wheel-radius calibration.",
                    dev * 100.0, linear_scale_x_, linear_scale_y_, angular_scale_z_);
      }
    }
  }

 private:
  static constexpr double kMaxSpeedMps = 1.2;
  static constexpr double kMaxImuStepRad = 0.8;
  static constexpr double kOdomTimeoutSec = 0.25;
  static constexpr double kImuTimeoutSec = 0.30;
  static constexpr double kCmdTimeoutSec = 0.30;

  static double mono_now() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    const double now_m = mono_now();
    const double px = msg->pose.pose.position.x;
    const double py = msg->pose.pose.position.y;
    const auto& q = msg->pose.pose.orientation;
    const double oyaw = yaw_from_quat(q.x, q.y, q.z, q.w);
    double vx = msg->twist.twist.linear.x;
    double vy = msg->twist.twist.linear.y;
    double wz = msg->twist.twist.angular.z;

    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(oyaw) ||
        !std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) {
      return;
    }

    std::lock_guard<std::mutex> lk(mtx_);
    if (has_prev_odom_) {
      const double dt = now_m - prev_odom_t_;
      const double dyaw = wrap_angle(oyaw - prev_odom_yaw_);
      if (std::abs(dyaw) <= kMaxImuStepRad) {
        pending_enc_dyaw_ = wrap_angle(pending_enc_dyaw_ + dyaw * angular_scale_z_);
      }
      if (std::abs(vx) < 1e-5 && std::abs(vy) < 1e-5 && dt >= 0.002 && dt <= 0.5) {
        const double dx_w = px - prev_odom_x_;
        const double dy_w = py - prev_odom_y_;
        if (std::hypot(dx_w, dy_w) > 1e-6) {
          const double c = std::cos(oyaw);
          const double s = std::sin(oyaw);
          vx = (dx_w * c + dy_w * s) / dt;
          vy = (-dx_w * s + dy_w * c) / dt;
          if (std::abs(wz) < 1e-5) {
            wz = dyaw / dt;
          }
        }
      }
    }

    vx *= linear_scale_x_;
    vy *= linear_scale_y_;
    wz *= angular_scale_z_;
    if (std::abs(vx) > kMaxSpeedMps || std::abs(vy) > kMaxSpeedMps) {
      return;
    }

    enc_vx_ = (std::abs(vx) < 0.002) ? 0.0 : vx;
    enc_vy_ = (std::abs(vy) < 0.002) ? 0.0 : vy;
    enc_wz_ = (std::abs(wz) < 1e-5) ? 0.0 : wz;
    prev_odom_t_ = now_m;
    prev_odom_x_ = px;
    prev_odom_y_ = py;
    prev_odom_yaw_ = oyaw;
    has_prev_odom_ = true;
    last_odom_m_ = now_m;
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    const double now_m = mono_now();
    const auto& q = msg->orientation;
    const double imu_yaw = yaw_from_quat(q.x, q.y, q.z, q.w);
    double imu_wz = msg->angular_velocity.z;
    if (!std::isfinite(imu_yaw) || !std::isfinite(imu_wz)) {
      return;
    }

    std::lock_guard<std::mutex> lk(mtx_);
    if (has_prev_imu_) {
      const double dt_imu = now_m - last_imu_m_;
      double dyaw = wrap_angle(imu_yaw - prev_imu_yaw_);
      if (std::abs(dyaw) <= kMaxImuStepRad) {
        if (std::abs(imu_wz) < 1e-4 && dt_imu > 0.001 && dt_imu < 0.25) {
          imu_wz = dyaw / dt_imu;
        }
        // Startup stationary gyro bias estimation
        if (!bias_calibrated_) {
          if (bias_start_m_ < 0.0) bias_start_m_ = now_m;
          const bool odom_still = !has_prev_odom_ ||
              (std::abs(enc_vx_) < 0.003 && std::abs(enc_vy_) < 0.003 && std::abs(enc_wz_) < 0.01);
          const bool cmd_still = (now_m - last_cmd_m_ > kCmdTimeoutSec) ||
              (std::abs(cmd_vx_) < 0.003 && std::abs(cmd_vy_) < 0.003 && std::abs(cmd_wz_) < 0.01);
          if (odom_still && cmd_still && std::abs(imu_wz) < 0.08) {
            bias_accum_ += imu_wz;
            ++bias_samples_;
          }
          if ((now_m - bias_start_m_) >= gyro_bias_calib_sec_) {
            if (bias_samples_ >= 10) {
              gyro_z_bias_ = bias_accum_ / static_cast<double>(bias_samples_);
            }
            bias_calibrated_ = true;
            bias_log_pending_ = true;
          }
        }
        if (bias_calibrated_ && dt_imu > 0.0 && dt_imu < 0.25) {
          dyaw = wrap_angle(dyaw - gyro_z_bias_ * dt_imu);
        }
        pending_imu_dyaw_ = wrap_angle(pending_imu_dyaw_ + dyaw);
      }
    }
    prev_imu_yaw_ = imu_yaw;
    imu_wz_ = imu_wz - (bias_calibrated_ ? gyro_z_bias_ : 0.0);
    last_imu_m_ = now_m;
    has_prev_imu_ = true;
  }

  void on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg) {
    const double vx = msg->linear.x;
    const double vy = msg->linear.y;
    const double wz = msg->angular.z;
    if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) {
      return;
    }
    std::lock_guard<std::mutex> lk(mtx_);
    cmd_vx_ = vx;
    cmd_vy_ = vy;
    cmd_wz_ = wz;
    last_cmd_m_ = mono_now();
  }

  void on_timer() {
    const double now_m = mono_now();
    double x = 0.0, y = 0.0, yaw = 0.0, vx = 0.0, vy = 0.0, wz = 0.0;
    bool imu_fresh = false;
    bool log_src = false;
    std::string src;
    bool log_bias = false;
    double bias_val = 0.0;
    int bias_n = 0;

    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (bias_log_pending_) {
        bias_log_pending_ = false;
        log_bias = true;
        bias_val = gyro_z_bias_;
        bias_n = bias_samples_;
      }
      if (last_step_m_ < 0.0) {
        last_step_m_ = now_m;
      } else {
        const double dt = std::max(0.0, std::min(0.2, now_m - last_step_m_));
        last_step_m_ = now_m;

        const bool odom_fresh = (last_odom_m_ > 0.0) && ((now_m - last_odom_m_) <= kOdomTimeoutSec);
        imu_fresh = (last_imu_m_ > 0.0) && ((now_m - last_imu_m_) <= kImuTimeoutSec);
        const bool cmd_fresh = (last_cmd_m_ > 0.0) && ((now_m - last_cmd_m_) <= kCmdTimeoutSec);

        const double cvx = cmd_fresh ? cmd_vx_ : 0.0;
        const double cvy = cmd_fresh ? cmd_vy_ : 0.0;
        const double cwz = cmd_fresh ? cmd_wz_ : 0.0;

        if (odom_fresh) {
          vx = enc_vx_;
          vy = enc_vy_;
          vel_source_ = "encoder";
        } else if (allow_cmd_fallback_) {
          vx = cvx;
          vy = cvy;
          vel_source_ = "cmd_vel";
        } else {
          vx = 0.0;
          vy = 0.0;
          vel_source_ = "none";
        }

        const double imu_dyaw = pending_imu_dyaw_;
        pending_imu_dyaw_ = 0.0;
        const double enc_dyaw = pending_enc_dyaw_;
        pending_enc_dyaw_ = 0.0;

        const double rate_est = (dt > 1e-4) ? (imu_dyaw / dt) : imu_wz_;
        const bool stationary =
            (std::abs(vx) < 1e-3) &&
            (std::abs(vy) < 1e-3) &&
            (std::abs(cwz) < 1e-3) &&
            (!odom_fresh || std::abs(enc_wz_) < 1e-3) &&
            (!imu_fresh || (std::abs(imu_wz_) < zupt_wz_deadband_ && std::abs(rate_est) < zupt_wz_deadband_));

        double dyaw = 0.0;
        if (stationary) {
          dyaw = 0.0;
          wz = 0.0;
        } else if (imu_fresh) {
          if (odom_fresh && std::abs(enc_dyaw) > 1e-6) {
            dyaw = wrap_angle(0.90 * imu_dyaw + 0.10 * enc_dyaw);
          } else {
            dyaw = imu_dyaw;
          }
          wz = (std::abs(imu_wz_) > 1e-4) ? imu_wz_ : ((dt > 1e-4) ? (dyaw / dt) : 0.0);
        } else if (odom_fresh) {
          dyaw = enc_dyaw;
          wz = enc_wz_;
        } else {
          dyaw = cwz * dt;
          wz = cwz;
        }

        if (dt > 0.0) {
          const double mid_yaw = wrap_angle(yaw_ + 0.5 * dyaw);
          const double c = std::cos(mid_yaw);
          const double s = std::sin(mid_yaw);
          x_ += (vx * c - vy * s) * dt;
          y_ += (vx * s + vy * c) * dt;
          yaw_ = wrap_angle(yaw_ + dyaw);
        }

        vx_ = vx;
        vy_ = vy;
        wz_ = wz;
      }

      x = x_; y = y_; yaw = yaw_;
      vx = vx_; vy = vy_; wz = wz_;
      src = vel_source_;
      if (src != "none" && src != last_logged_source_) {
        last_logged_source_ = src;
        log_src = true;
      }
    }

    if (log_bias) {
      RCLCPP_INFO(get_logger(), "IMU gyro Z bias calibrated: %.6f rad/s (%d samples)", bias_val, bias_n);
    }
    if (log_src) {
      RCLCPP_INFO(get_logger(), "Odom fusion active velocity source: %s", src.c_str());
    }

    const auto stamp = now();
    double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
    quat_from_yaw(yaw, qx, qy, qz, qw);

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = odom_frame_;
    tf_msg.child_frame_id = base_frame_;
    tf_msg.transform.translation.x = x;
    tf_msg.transform.translation.y = y;
    tf_msg.transform.translation.z = 0.0;
    tf_msg.transform.rotation.x = qx;
    tf_msg.transform.rotation.y = qy;
    tf_msg.transform.rotation.z = qz;
    tf_msg.transform.rotation.w = qw;
    tf_broadcaster_->sendTransform(tf_msg);

    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = stamp;
    odom_msg.header.frame_id = odom_frame_;
    odom_msg.child_frame_id = base_frame_;
    odom_msg.pose.pose.position.x = x;
    odom_msg.pose.pose.position.y = y;
    odom_msg.pose.pose.position.z = 0.0;
    odom_msg.pose.pose.orientation.x = qx;
    odom_msg.pose.pose.orientation.y = qy;
    odom_msg.pose.pose.orientation.z = qz;
    odom_msg.pose.pose.orientation.w = qw;
    odom_msg.pose.covariance[0] = 0.02;
    // Contract with instinct_web_bridge: covariance[1] signals IMU freshness
    odom_msg.pose.covariance[1] = imu_fresh ? 1.0 : 0.0;
    odom_msg.pose.covariance[7] = 0.02;
    odom_msg.pose.covariance[35] = 0.01;
    odom_msg.twist.twist.linear.x = vx;
    odom_msg.twist.twist.linear.y = vy;
    odom_msg.twist.twist.angular.z = wz;
    // vel_source enum on twist.covariance[0]; see file header for the contract.
    // Consumers must treat non-integer values (legacy 0.02) as unknown, not as 0.
    odom_msg.twist.covariance[0] = vel_source_code(src);
    odom_msg.twist.covariance[7] = 0.02;
    odom_msg.twist.covariance[35] = 0.01;
    pub_odom_->publish(odom_msg);
  }

  std::string odom_frame_;
  std::string base_frame_;
  bool allow_cmd_fallback_{true};
  double linear_scale_x_{1.0};
  double linear_scale_y_{1.0};
  double angular_scale_z_{1.0};
  double gyro_bias_calib_sec_{1.5};
  double zupt_wz_deadband_{0.018};

  std::mutex mtx_;
  double x_{0.0}, y_{0.0}, yaw_{0.0};
  double vx_{0.0}, vy_{0.0}, wz_{0.0};
  std::string vel_source_{"none"};
  std::string last_logged_source_;

  double last_step_m_{-1.0};
  double last_odom_m_{-1.0};
  bool has_prev_odom_{false};
  double prev_odom_t_{0.0}, prev_odom_x_{0.0}, prev_odom_y_{0.0}, prev_odom_yaw_{0.0};
  double enc_vx_{0.0}, enc_vy_{0.0}, enc_wz_{0.0}, pending_enc_dyaw_{0.0};

  double last_imu_m_{-1.0};
  bool has_prev_imu_{false};
  double prev_imu_yaw_{0.0}, imu_wz_{0.0}, pending_imu_dyaw_{0.0};
  double bias_start_m_{-1.0}, bias_accum_{0.0}, gyro_z_bias_{0.0};
  int bias_samples_{0};
  bool bias_calibrated_{false};
  bool bias_log_pending_{false};

  double last_cmd_m_{-1.0};
  double cmd_vx_{0.0}, cmd_vy_{0.0}, cmd_wz_{0.0};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomFusionCppNode>());
  rclcpp::shutdown();
  return 0;
}
