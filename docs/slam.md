# 从首帧崩溃到地图输出

RK3588 · Ubuntu 20.04 · ROS 2 Foxy · SLAM Toolbox 2.4.1

### 1　先看崩溃发生在什么时候

车端日志摘录

```text
Registering sensor: [Custom Described Lidar]
Mapper FATAL ERROR - unable to get pointer in probability search!
```

在传感器注册后首次匹配即退出。沿 Karto 的 `ScanMatcher::Create` 检查搜索窗口。窗口宽度除以步长要得到整数，区间数加一才是采样点数。两端再加等宽边界不会改变奇偶性。因此这里需要偶数个区间，才能在中央保留一个采样点。

| 搜索窗口 | 旧值 | 修改后 | 采样点 |
|---|---|---|---|
| 局部相关匹配 | 0.45 / 0.01 = 45 | 0.50 / 0.01 = 50 | 51 |
| 回环 | 8 / 0.03 ≈ 266.67 | 8 / 0.05 = 160 | 161 |

保持输出地图的栅格分辨率 0.03 m 不变。[配置文件](../config/instinct_slam_toolbox.yaml) · [参数回归](../tests/test_grid.py)

### 2　节点已经存活，为什么仍然没有地图

对齐扫描时间与最新 `odom → base_footprint` 变换后，发现到达时扫描时间领先约 2–20 ms。按当前扫描周期和角速度把每束激光折算到扫描中点后，还要检查输出帧交给 TF 的时刻。

[历史预处理节点](https://github.com/EV-Instinct/rk3588-ros2-mobile-robot/blob/0ef9cdb03fe94fc6991d8ddd1de446cc23416963/src/laser_scan_cleaner_cpp.cpp)在本机驱动上试验了 `t_out = t_in − scan_duration / 2`。10 Hz 时相当于回退约 50 ms，使查询落入已有 TF 区间。节点对周期设有效范围，避免使用异常值。

这个偏移依赖驱动对时间戳的定义。只有输入代表扫描结束时刻，减半周期才直接对应中点。如果驱动标记第一束，应从首束时刻向后推算，并检查时钟及 TF 发布延迟。此次静态恢复不能证明运动补偿方向在所有驱动上均正确。

### 3　日志与测量分开计数

历史记录中原始扫描约 10.1 Hz，处理后约 10.0 Hz，静止地图为 288 × 248，分辨率 0.03 m，发布频率约 0.7 Hz。某个 10 秒窗口有 1,254 条过滤器丢弃日志，另一次复测记录为零。期间还观察过残留进程造成处理话题约 58 Hz 的异常高频。无法证明两次窗口和端点完全相同，故不计算丢帧率或归因比例。

### 4　公开版如何处理

按 [Foxy 消息定义](https://github.com/ros2/common_interfaces/blob/foxy/sensor_msgs/msg/LaserScan.msg)，默认输入指向第一束。跨度取 (N − 1) × time_increment，末束模式需显式选择。没有可用角速度时不做运动补偿。首束模式保持原始采样时刻。有效旋转补偿后输出中点时间并将逐束增量置零。若网格变化且不能补偿，舍弃该帧，避免错配时间。历史驱动的实际打点位置未经独立验证。[合成实验](bench.md)区分帧周期和采样跨度。
