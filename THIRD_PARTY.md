# 环境与来源

- 构建使用 [ROS 官方容器](https://hub.docker.com/_/ros) 中的 ROS 2 Foxy、ament、colcon、rclcpp、rclpy、launch_ros 和标准消息。Foxy 用于与原始工程版本对照。
- 消息语义参见 [LaserScan](https://github.com/ros2/common_interfaces/blob/foxy/sensor_msgs/msg/LaserScan.msg) 与 [Odometry](https://github.com/ros2/common_interfaces/blob/foxy/nav_msgs/msg/Odometry.msg)。
- 历史建图实验依赖 [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)。公开配置为项目实验参数。未包含原厂镜像、RT-Thread 固件、RF2O 或 Karto 实现。
- 界面图来自配套控制台的历史实车联调。仓库未授予第三方组件的额外许可。
