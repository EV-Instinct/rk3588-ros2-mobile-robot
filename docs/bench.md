# 误差从哪里来

[实验代码](../tests/trajectory.cpp) · [逐秒采样](trajectory.csv) · [C++ 边界测试](../tests/core_checks.cpp) · [ROS 话题测试](../tests/ros_smoke.py)

## 01　恒角速度圆周运动

以 0.4 m/s、0.6 rad/s 运动 20 s，真值由解析式给出。令 R = v / ω，位置为 (R sin ωt, R(1 − cos ωt))。IMU 四元数转出的航向在本实验中使用理想值，雷达位置也保持理想值，只给雷达航向注入 0.002t rad 偏差。

[配对器](../include/instinct/pairing.hpp)缓存最近 256 个 IMU 航向，保留一个最新待配对位姿。在雷达时间戳两侧寻找姿态，用最短角差插值，跨 ±π 时仍沿短弧旋转。将世界系位移转回前一雷达车体系，再按本地估计航向旋回积分。它是确定性的平面增量估计，没有实现 EKF 或扫描匹配。

![合成轨迹误差](../assets/trajectory.svg)

200 次输出中最大位置误差 27.9347 mm。理想 IMU 给出了航向，因此航向残差接近浮点舍入误差。雷达航向的扰动仍会通过车体系位移影响平移。未引入噪声、打滑或外参误差。

## 02　扫描周期与采样跨度

101 束测量间隔 0.8 ms，有效跨度 80 ms，帧周期为 100 ms，角速度 0.6 rad/s。按每束相对中点的时间计算理论旋转，比较三种处理的角度均方根残差。

| 模型 | 残差 (mrad) |
|---|---:|
| 不补偿 | 13.9943 |
| 按 100 ms 帧周期补偿 | 3.49857 |
| 按 80 ms 逐束跨度补偿 | 约 0 |

最后一行是相同恒角速度模型的数值自洽检查。实际分箱、时间抖动、平移和安装偏差均不在此指标内。

## 03　数据过期

- 时间采用纳秒，IMU 括区间不超过 80 ms，IMU 年龄上限 300 ms，位姿年龄上限 350 ms。首对建立局部原点，重复和无效输入没有估计输出。
- 过期或明显时钟回跳结束本次估计。墙钟看门狗独立检查输出停滞。节点重启才会建立新原点。
- 假设 IMU 航向与底盘轴已对齐，里程计子帧为 `base_footprint`。协方差使用未标定示例值，来源和状态仅通过诊断消息发布。
- [集成用例](../tests/ros_smoke.py)验证两节点的消息传输、无角速度时保留时间、有效角速度时中点重采样、无效距离清洗和过期停发。

## 重建曲线

在仓库根目录、装有 g++ 和 Python 3 的 Linux 环境中运行。完整测试入口见[首页](../README.md)。

```bash
g++ -std=c++17 -Wall -Wextra -Werror -Iinclude tests/trajectory.cpp -o /tmp/instinct-trajectory
/tmp/instinct-trajectory > /tmp/trajectory.csv
python3 tools/plot.py < /tmp/trajectory.csv > /tmp/trajectory.svg
```
