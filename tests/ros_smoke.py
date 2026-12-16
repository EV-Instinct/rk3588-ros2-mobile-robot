"""Exercise both compiled nodes over local DDS using synthetic data only."""
import math
import os
import signal
import subprocess
import time
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan

NS = 10**9


def run():
    assert os.environ["ROS_DOMAIN_ID"] == "0"
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    rclpy.init()
    node = rclpy.create_node("offline_check", namespace="/bench")
    imu = node.create_publisher(Imu, "imu", 20)
    pose = node.create_publisher(Odometry, "odom_lidar", 10)
    raw = node.create_publisher(LaserScan, "scan", 10)
    scans, estimates, reports = [], [], []
    node.create_subscription(LaserScan, "scan_filtered", scans.append, 10)
    node.create_subscription(Odometry, "estimate", estimates.append, 10)
    node.create_subscription(DiagnosticArray, "diagnostics", reports.append, 10)

    def spin(until, limit=3):
        deadline = time.monotonic() + limit
        while not until():
            if time.monotonic() > deadline:
                raise TimeoutError((len(scans), len(estimates), len(reports)))
            rclpy.spin_once(node, timeout_sec=.01)

    def stamp(offset=0):
        return rclpy.time.Time(nanoseconds=base + offset*1000000).to_msg()

    def orientation(offset, rate):
        m = Imu()
        m.header.stamp = stamp(offset)
        m.orientation.w = 1.
        m.angular_velocity.z = rate
        imu.publish(m)

    def position(offset, x):
        m = Odometry()
        m.header.stamp = stamp(offset)
        m.header.frame_id = "rf2o"
        m.child_frame_id = "base_footprint"
        m.pose.pose.orientation.w = 1.
        m.pose.pose.position.x = x
        pose.publish(m)

    proc = subprocess.Popen(["ros2", "launch", "instinct_mapping", "replay.launch.py"],
                            start_new_session=True)
    try:
        spin(lambda: reports and imu.get_subscription_count() == 2 and
             raw.get_subscription_count() == 1 and pose.get_subscription_count() == 1
             and node.count_publishers("/bench/estimate") == 1
             and node.count_publishers("/bench/scan_filtered") == 1, 15)
        base = node.get_clock().now().nanoseconds - 90000000
        s = LaserScan()
        s.header.stamp = stamp()
        s.header.frame_id = "laser"
        s.angle_min, s.angle_max, s.angle_increment = -.5, .5, .01
        s.time_increment, s.scan_time = .0005, .1
        s.range_min, s.range_max = .1, 10.
        s.ranges = [2.] * 101
        s.ranges[40] = float("inf")
        s.ranges[70] = 9.
        raw.publish(s)
        spin(lambda: scans)
        assert scans[0].header.stamp == s.header.stamp
        assert math.isnan(scans[0].ranges[40]) and math.isnan(scans[0].ranges[70])
        assert scans[0].ranges[10] == 2.
        base = node.get_clock().now().nanoseconds - 65000000
        orientation(0, .6)
        orientation(20, .6)
        position(10, 0.)
        spin(lambda: any(r.status[0].message == "origin" for r in reports))
        assert not estimates
        # Give the next bracket its own timestamps, even on a busy executor.
        base = node.get_clock().now().nanoseconds - 35000000
        orientation(0, .6)
        orientation(20, .6)
        position(10, .01)
        spin(lambda: estimates)
        e = estimates[0]
        assert e.header.stamp == stamp(10) and abs(e.pose.pose.position.x-.01) < 1e-6
        assert e.twist.covariance[0] == .02 and e.pose.covariance[1] == 0.
        s.header.stamp = stamp(10)
        raw.publish(s)
        spin(lambda: len(scans) == 2)
        corrected = scans[1]
        assert corrected.time_increment == 0.
        assert abs(rclpy.time.Time.from_msg(corrected.header.stamp).nanoseconds -
                   (base + 35000000)) < 10
        spin(lambda: any(r.status[0].values[0].value == "lidar_pose+imu_yaw" for r in reports))
        spin(lambda: reports[-1].status[0].level == reports[-1].status[0].ERROR)
        assert len(estimates) == 1
        print("PASS: scan timing, filtering, pairing, diagnostic source and expiry")
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=15)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run()
