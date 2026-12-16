![RK3588 Rover](assets/header.svg)

# RK3588 双系统移动机器人

[静态建图排障记录](docs/slam.md) · [激光预处理](src/laser_scan_cleaner_cpp.cpp) · [里程计融合](src/instinct_odom_fusion_cpp.cpp) · [配套控制台](https://github.com/EV-Instinct/instinct-robotics-console)

雷达持续出帧，建图节点却在注册传感器后退出。修复搜索网格后，进程存活了，地图仍然没有出现。第二次排查沿着激光帧、时间戳和 TF 缓存追踪，最终在静止实车上恢复了地图输出。

## 系统分工

```mermaid
flowchart LR
  subgraph RK3588
    RT["CPU 6–7 · RT-Thread<br/>电机驱动与编码器"] <-->|"micro-ROS · UDP / ivshmem"| OS["CPU 0–5 · Ubuntu 20.04<br/>ROS 2 Foxy"]
  end
  L["激光雷达"] --> SC["扫描清洗与运动补偿"]
  I["IMU"] --> SC
  I --> F["里程计融合"]
  OS -->|"/odom"| F
  F -->|TF| S["SLAM Toolbox"]
  SC -->|"/scan_filtered"| S
  S --> M["/map"]
```

在厂商虚拟化平台上做系统集成，重点处理双系统通信、传感器接入、C++ 扫描预处理和建图联调。Linux 应用层与底盘接口版本不同，联调时统一使用 Domain 0，并按底盘 v1.0.0 接口确认通信参数。底盘实时任务与 Linux 节点运行在同一颗 RK3588 上。

## 静态复测 · 2026-11-28

| 观察项 | 排查前 | 修复后 |
|---|---|---|
| 首帧 | Mapper 异常退出 | 能持续处理扫描 |
| 消息过滤器丢弃日志 | 10 秒内 1,254 条 | 复测窗口内 0 条 |
| 地图 | 未产出 | 约 0.7 Hz，288 × 248，0.03 m/格 |

日志行数不能直接换算为物理激光帧数。该次实验没有覆盖移动建图精度、闭环质量和自主导航成功率。

## 离线检查

在仓库根目录运行 `python -m unittest discover -s tests -v`。只需 Python 3，可检查[配置](config/instinct_slam_toolbox.yaml)中的两个搜索窗口，以及旧参数的失败条件。

如需编译，将本仓库放在独立 ROS 2 工作空间的 `src` 下。在已安装依赖的车端开发环境中，从该工作空间根目录执行以下命令。仅构建，不启动节点。

```bash
source /opt/ros/foxy/setup.bash
source `/Desktop/rock_ws/ros_ws/install/setup.bash
export ROS_DOMAIN_ID=0
colcon build --packages-select instinct_mapping
```

公开包汇集不同实验阶段的两个节点与一份配置，未包含厂商固件、完整部署服务或实车凭据。独立打包后的 C++ 构建及上车运行尚待验证。融合节点实验版使用协方差槽传递来源标记，且支持指令回退。接入其他定位系统前应将标记移至单独消息，不能把估计速度当作编码器反馈。
