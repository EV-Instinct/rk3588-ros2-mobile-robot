# RK3588 双系统移动机器人

我在厂商提供的 Linux 与 RT-Thread 双系统底盘上，负责通信适配、传感器联调、建图排障和地图管理。

**[打开实测页面 ↗](https://ev-instinct.github.io/instinct-robotics-console/robot/)**　·　[64 条功能改进](docs/evolution.md)　·　[系统架构](docs/integration.md)　·　[English](README_EN.md)

| 遇到的问题 | 我的判断与改法 | 验证结果 |
|---|---|---|
| [雷达有数据，地图却是空的](https://ev-instinct.github.io/instinct-robotics-console/robot/#R13) | 扫描比坐标变换快了 2～20 ms。我修正搜索网格，再把扫描时间前移半个周期。 | 实车恢复出图，静态地图 **288 × 248 格** |
| [地图保存了，却无法续建](https://ev-instinct.github.io/instinct-robotics-console/robot/#R50) | 文件齐全仍可能缺少位姿约束。我把保存和加载拆成两次检查。 | **4 份文件**逐一校验，无约束样图被拦截，含 **40 条约束**的旧图加载成功 |
| [车没动，墙面却在闪](https://ev-instinct.github.io/instinct-robotics-console/robot/#R61) | 整屏重绘会放大采样抖动。我改用 SVG 分层绘制，静止时匹配邻近点。 | 两段静止录屏共 **1,343 帧**，**0 帧**触发画面异常阈值 |
| [界面有位姿，底盘有反馈吗？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R45) | 我把融合估计和轮速反馈分开显示，同时核对 5 路话题。 | **12 秒**内融合里程计 **360 帧**，原始里程计 **0 帧** |
| [规划能走，控制层却判停](https://ev-instinct.github.io/instinct-robotics-console/robot/#R25) | 我对比规划前视和判停范围，将候选前视时间从 1.2 调至 3 秒。 | 0.12 m/s 恒速模型中，前视由 **0.144 m** 增至 **0.360 m**，覆盖 **0.311 m** 判停范围 |

[建图排障过程](docs/slam.md) · [离线轨迹实验](docs/bench.md) · [控制台源码](https://github.com/EV-Instinct/instinct-robotics-console)

![实车静态建图](assets/mapping.png)

以下公开代码用于离线复现扫描时序与传感器配对。上表实车记录来自完整车端工程。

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
