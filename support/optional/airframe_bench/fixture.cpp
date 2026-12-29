// Static, deterministic synthetic room. No simulator, serial or network driver.
#include <cmath>
#include <thread>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

using Cloud = livox_ros_driver2::msg::CustomMsg;
using Imu = sensor_msgs::msg::Imu;

int main(int argc, char **argv) {
  if (!std::getenv("ROS_DOMAIN_ID") || std::string(std::getenv("ROS_DOMAIN_ID")) != "65")
    return 2;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("static_room");
  auto clouds = node->create_publisher<Cloud>("/fixture/livox/lidar", rclcpp::SensorDataQoS());
  auto imus = node->create_publisher<Imu>("/fixture/livox/imu", rclcpp::SensorDataQoS());
  Cloud scan;
  scan.header.frame_id = "livox_frame";
  scan.points.resize(4000);
  scan.point_num = scan.points.size();
  // Intersect rays with a static box. Identical scans deliberately isolate timing.
  for (unsigned i = 0; i < scan.points.size(); ++i) {
    double a = i * 2.3999632297, el = .395 + .50 * std::sin(i * .3211);
    double x = std::cos(a), y = std::sin(a), z = std::tan(el);
    double d = std::min(4. / std::abs(x), 3.5 / std::max(1e-6, std::abs(y)));
    d = std::min(d, z >= 0 ? 3. / std::max(1e-6,z) : -.65 / z);
    auto &p = scan.points[i];
    p.x = x*d; p.y = y*d; p.z = z*d;
    p.line = i%4; p.tag = 0x10; p.reflectivity = 90; p.offset_time = 5000*i;
  }
  Imu imu;
  imu.header.frame_id = scan.header.frame_id;
  imu.orientation_covariance[0] = -1.;
  imu.linear_acceleration.z = 1.;  // Livox driver reports g
  auto next = std::chrono::steady_clock::now();
  for (int64_t i = 1; rclcpp::ok(); ++i) {
    next += std::chrono::milliseconds(5);
    std::this_thread::sleep_until(next);
    auto ns = int64_t(100000000000) + i*5000000;
    imu.header.stamp = rclcpp::Time(ns);
    imus->publish(imu);
    if (!(i % 4)) {
      scan.timebase = ns - 20000000;
      scan.header.stamp = rclcpp::Time(ns - 20000000);
      clouds->publish(scan);
    }
  }
  rclcpp::shutdown();
}
