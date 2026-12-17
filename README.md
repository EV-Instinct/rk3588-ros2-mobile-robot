[![RK3588 Mobile Robot · 合成轨迹与位置误差](assets/header.svg)](https://ev-instinct.github.io/instinct-robotics-console/robot/)

# RK3588 双系统移动机器人

[![Foxy offline checks](https://github.com/EV-Instinct/rk3588-ros2-mobile-robot/actions/workflows/foxy.yml/badge.svg)](https://github.com/EV-Instinct/rk3588-ros2-mobile-robot/actions/workflows/foxy.yml)　[项目展示](https://ev-instinct.github.io/instinct-robotics-console/robot/)　·　[系统架构](docs/integration.md)　·　[功能对照](docs/evolution.md)　·　[English](README_EN.md)

厂商提供 RK3588 虚拟化平台、底盘固件和传感器驱动。我在 Linux 应用层完成 micro-ROS 接口适配、激光与 IMU 数据处理、静态建图调试和地图管理，并开发了配套的 [Windows 控制台](https://github.com/EV-Instinct/instinct-robotics-console)。

## 从首帧异常到稳定出图

**第一处故障发生在扫描匹配。** Karto 的局部搜索窗口只有 45 个区间，网格没有中心采样点。我把窗口从 0.45 m 调到 0.50 m，同时修正回环步长。进程不再退出，地图仍为空。

**第二处故障发生在时间对齐。** 扫描时间领先最新里程计变换约 2–20 ms。我在当时的驱动环境中把时间基准前移半个周期，恢复了静态地图输出。公开版区分首束和末束时间戳，避免把这个偏移直接套到其他雷达。[排障过程与驱动假设](docs/slam.md)

| 过滤扫描 | 静态地图 | 栅格分辨率 | 地图尺寸 |
|---|---|---|---|
| 10.0 Hz | 约 0.7 Hz | 0.03 m | 288 × 248 格 |

[![桌面端实车静态建图截图](assets/mapping.png)](https://ev-instinct.github.io/instinct-robotics-console/robot/#R13)

## 其他改进

| 模块 | 关键改动 | 验证范围 |
|---|---|---|
| [续建管理](https://ev-instinct.github.io/instinct-robotics-console/robot/#R50) | 校验 4 份文件，再检查位姿约束 | 无约束样图被拦截，含 40 条约束的旧图成功加载 |
| [里程计诊断](https://ev-instinct.github.io/instinct-robotics-console/robot/#R45) | 独立采集 5 路话题 | 12 秒内融合 360 帧、原始 0 帧，定位到底盘反馈缺失 |
| [导航规划](https://ev-instinct.github.io/instinct-robotics-console/robot/#R25) | 比较局部规划前视与判停范围 | 恒速模型下，候选前视从 0.144 m 增至 0.360 m。仅离线推算 |

## 代码入口

- [激光时间基准](include/instinct/timing.hpp) · [IMU 与雷达配对](include/instinct/pairing.hpp) · [边界测试](tests/core_checks.cpp)
- [合成轨迹实验](tests/trajectory.cpp) · [ROS 话题测试](tests/ros_smoke.py) · [地图与录包检查](tools/audit.py)

公开包用于离线复现扫描时序和传感器配对。实车记录来自原有车端工程。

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
