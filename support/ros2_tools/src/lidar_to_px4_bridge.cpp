#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>

class LidarToPx4Bridge : public rclcpp::Node {
  using Odom = nav_msgs::msg::Odometry;
  using Pose = geometry_msgs::msg::PoseStamped;

public:
  LidarToPx4Bridge() : Node("lidar_to_px4_bridge") {
    auto input = declare_parameter<std::string>("real_robot_odom_topic", "/aft_mapped_to_init");
#ifdef QUAD_BENCH_ONLY
    auto output = declare_parameter<std::string>("vision_pose_topic", "/bench/vision_pose");
    const auto resolved = get_node_topics_interface()->resolve_topic_name(output);
    if (resolved != "/bench/vision_pose" && resolved != "/check/result")
      throw std::invalid_argument("bench executable accepts only preview topics");
#else
    auto output = declare_parameter<std::string>("vision_pose_topic", "/mavros/vision_pose/pose");
#endif
    // Opt in only for an aligned IMU and a known sensor clock.
    source_stamp_ = declare_parameter<bool>("use_odom_stamp", false);
    auto arm = declare_parameter<std::vector<double>>("base_to_imu_m", {0., 0., 0.});
    if (arm.size() != 3 || !std::all_of(arm.begin(), arm.end(),
        [](double v) { return std::isfinite(v); })) {
      throw std::invalid_argument("base_to_imu_m needs three finite FLU offsets");
    }
    arm_.setValue(arm[0], arm[1], arm[2]);
    pub_ = create_publisher<Pose>(output, 10);
    sub_ = create_subscription<Odom>(input, 10, [this](const Odom &msg) { process(msg); });
    RCLCPP_INFO(get_logger(), "%s -> %s", sub_->get_topic_name(), pub_->get_topic_name());
  }

private:
  void process(const Odom &msg) {
    const auto &p = msg.pose.pose.position;
    const auto &q = msg.pose.pose.orientation;
    tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
    const double n2 = rotation.length2();
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(n2) || std::abs(n2 - 1.) > 0.02) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid odometry pose");
      return;
    }
    Pose out;
    if (source_stamp_) {
      const auto &t = msg.header.stamp;
      const auto ns = static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;
      if (t.nanosec >= 1000000000u || ns <= last_stamp_ns_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Non-increasing odometry stamp");
        return;
      }
      last_stamp_ns_ = ns;
      out.header.stamp = t;
    } else {
      out.header.stamp = now();
    }
    // Retain the local world origin. The mission field transform belongs upstream.
    out.header.frame_id = "map";
    rotation.normalize();
    const auto lever = tf2::quatRotate(rotation, arm_);
    out.pose.position.x = p.x - lever.x();
    out.pose.position.y = p.y - lever.y();
    out.pose.position.z = p.z - lever.z();
    out.pose.orientation.x = rotation.x();
    out.pose.orientation.y = rotation.y();
    out.pose.orientation.z = rotation.z();
    out.pose.orientation.w = rotation.w();
    pub_->publish(out);
  }

  bool source_stamp_{false};
  int64_t last_stamp_ns_{0};
  tf2::Vector3 arm_;
  rclcpp::Subscription<Odom>::SharedPtr sub_;
  rclcpp::Publisher<Pose>::SharedPtr pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarToPx4Bridge>());
  rclcpp::shutdown();
  return 0;
}
