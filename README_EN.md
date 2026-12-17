# RK3588 mobile robot · ROS 2 Foxy

[Interactive engineering log (Chinese)](https://ev-instinct.github.io/instinct-robotics-console/robot/) · [Baseline and evidence matrix](docs/evolution.md)

[中文](README.md) · [C++ pairing](include/instinct/pairing.hpp) · [Laser timing](include/instinct/timing.hpp) · [Experiment CSV](docs/trajectory.csv)

The vendor platform runs Linux and RT-Thread on one RK3588. My integration work covers the micro-ROS link, sensor timing, static SLAM recovery, map storage and desktop diagnostics. The historical stationary test produced a map at approximately 0.7 Hz. It did not measure navigation accuracy.

Version 0.2 isolates two ROS nodes for offline experiments. A scan filter uses per-ray timing and optional constant-rate yaw compensation. A planar estimator interpolates IMU heading at each lidar odometry timestamp. It never integrates commands. The first valid pair sets the origin. Expired data stops output and is reported separately.

From the repository root on Linux with Docker installed:

```bash
docker run --rm --network none -v "$PWD:/source:ro" --entrypoint bash ros:foxy-ros-base-focal /source/tools/verify.sh
```

The test builds both nodes and exercises local DDS with synthetic inputs. No chassis, real sensors or robot credentials are needed. The 20 s analytical trajectory is a regression fixture, not a real-world accuracy measurement.

![Synthetic trajectory](assets/trajectory.svg)
