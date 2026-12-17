![RK3588 Rover](assets/header.svg)

# RK3588 双系统移动机器人

[![Foxy offline checks](https://github.com/EV-Instinct/rk3588-ros2-mobile-robot/actions/workflows/foxy.yml/badge.svg)](https://github.com/EV-Instinct/rk3588-ros2-mobile-robot/actions/workflows/foxy.yml)　[English](README_EN.md) · [建图排障](docs/slam.md) · [实验数据](docs/bench.md) · [系统集成](docs/integration.md) · [上位机](https://github.com/EV-Instinct/instinct-robotics-console)

**[打开交互项目页 ↗](https://ev-instinct.github.io/instinct-robotics-console/robot/)**　·　[厂商能力与个人改动](docs/evolution.md)　·　[逐文件差异](https://ev-instinct.github.io/instinct-robotics-console/robot/#diff)

| 我做的工作 | 验证结果 | 证据 |
|---|---|---|
| SLAM 搜索网格与 C++ 扫描时序 | 静止地图 288 × 248 格，扫描 10.0 Hz，地图约 0.7 Hz | [两次排障](docs/slam.md) |
| 遥控与反馈分路观测 | 架空 15 组输入与护栏采样，能逐点核对指令 | [交互曲线](https://ev-instinct.github.io/instinct-robotics-console/robot/#lab) |
| 导航前视与判停边界 | 恒速模型下 0.144 m 前视小于 0.311 m 判停包络 | [离线推算与限制](docs/evolution.md#导航) |
| 控制台雷达渲染 | 两段静止录像共 1,343 帧，区域阈值异常 0 帧 | [逐帧统计](https://ev-instinct.github.io/instinct-robotics-console/robot/frames.csv) |

56 条记录按实测、离线、源码与复核中分类。厂商平台、Nav2 和第三方 RF2O 分别标明来源。公开 C++ 包是离线复现实验，历史现场结果来自原车工程。

激光雷达约每秒发出 10 帧扫描，建图进程却在注册传感器后退出。第一次修正搜索网格后，进程恢复运行，地图仍未出现。第二轮检查扫描时间和 TF 覆盖范围，才在静止实车上看到了地图。

![V3.1 静态建图界面](assets/mapping.png)

*2026 年 12 月实车联调截图。橙色为局部环境边界，灰色区域尚未观测。图中机器人处于软件急停锁定状态。*

## 三条可以复核的技术线索

| 问题 | 处理 | 证据 |
|---|---|---|
| 首帧异常，节点恢复后仍无图 | 检查 Karto 网格奇偶性、扫描时间与 TF 覆盖范围 | [历史静态复测](docs/slam.md)中地图恢复到约 0.7 Hz |
| 同一帧的采样跨度与扫描周期不同 | 使用逐束时间，显式指定首束或末束时间基准 | [C++ 时间模型](include/instinct/timing.hpp) · [扫描清洗](src/laser_scan_cleaner_cpp.cpp) |
| 原始里程计缺失，融合话题仍在更新 | 将雷达位姿与 IMU 航向按时间配对，独立发布来源与过期状态 | [配对算法](include/instinct/pairing.hpp) · [ROS 节点](src/instinct_odom_fusion_cpp.cpp) |

**项目分工**　厂商平台提供 RK3588 虚拟化环境和 RT-Thread 底盘固件。我的工作覆盖双系统接口适配、传感器和 TF 联调、C++ 数据处理、建图排障及地图管理。公开包 v0.2 提供独立的离线验证环境，历史车端与本包的实现差异见[版本对照](docs/integration.md)。

## 复现实验

在克隆后的仓库根目录运行下列命令。首次运行需要下载官方镜像。容器运行时没有外部网络，源码只读挂载，不依赖底盘、雷达、模型或私有配置。

Linux / macOS

```bash
docker run --rm --network none -v "$PWD:/source:ro" --entrypoint bash ros:foxy-ros-base-focal /source/tools/verify.sh
```

Windows PowerShell

```powershell
docker run --rm --network none --mount "type=bind,source=$PWD,target=/source,readonly" --entrypoint bash ros:foxy-ros-base-focal /source/tools/verify.sh
```

[验证脚本](tools/verify.sh)构建两个 C++17 节点，执行 43 项断言、合成轨迹实验和 6 项 Python 测试，再通过 [ROS 2 Launch](launch/replay.launch.py) 启动节点并交换合成消息。末行应包含 `PASS: scan timing, filtering, pairing, diagnostic source and expiry`。

只有 Python 时，可运行 `python -m unittest discover -s tests -v` 检查网格、录包统计和地图文件。

## 一段有已知真值的轨迹

![合成圆周轨迹位置误差](assets/trajectory.svg)

20 秒内输入 2001 个 IMU 姿态与 201 个雷达位姿。第一对确定原点，随后输出 200 次估计。给雷达航向加入每秒 0.002 rad 偏差，保留理想位置和 IMU 航向，峰值位置误差为 27.93 mm。这个数值描述合成扰动下的算法行为，不能代替实车精度。[实验假设、源代码和 CSV](docs/bench.md)

## 接口边界

- `/bench/scan` + `/bench/imu` → `/bench/scan_filtered`
- `/bench/odom_lidar` + `/bench/imu` → `/bench/estimate` + `/bench/diagnostics`

雷达里程计位姿由测试程序提供。没有启动 RF2O、SLAM Toolbox 或导航栈，不发送运动指令，不发布车端 TF。仓库保留[历史建图配置](config/instinct_slam_toolbox.yaml)供复核。[第三方组件](THIRD_PARTY.md) · [版本记录](CHANGELOG.md)
