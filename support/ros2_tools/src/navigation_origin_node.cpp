#include <chrono>
#include <cmath>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "ros2_tools/pose_transforms.hpp"

namespace {

constexpr char navigation_frame[] = "startup_navigation";

std::string make_session_id() {
    std::random_device random;
    std::ostringstream output;
    output << std::hex << std::chrono::system_clock::now().time_since_epoch().count()
           << '-' << random() << random();
    return output.str();
}

class NavigationOriginNode final : public rclcpp::Node {
public:
    NavigationOriginNode()
        : Node("navigation_origin_node"), tf_(get_clock()), listener_(tf_),
          session_id_(make_session_id()) {
        rcl_interfaces::msg::ParameterDescriptor fixed;
        fixed.read_only = true;
        const auto odom_topic = declare_parameter<std::string>("odom_topic", "/aft_mapped_to_init", fixed);
        odom_child_frame_ = declare_parameter<std::string>("odom_child_frame", "body", fixed);
        base_frame_ = declare_parameter<std::string>("base_frame", "base_link", fixed);
        max_age_ = declare_parameter<double>("max_observation_age_s", 0.40, fixed);
        if (!std::isfinite(max_age_) || max_age_ <= 0.0 || max_age_ > 1.0) {
            throw std::invalid_argument("max_observation_age_s must be in (0, 1]");
        }
        origin_pub_ = create_publisher<std_msgs::msg::String>(
            "/navigation_origin", rclcpp::QoS(1).reliable().transient_local());
        pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("navigation_pose", rclcpp::SensorDataQoS());
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            odom_topic, rclcpp::SensorDataQoS(),
            [this](nav_msgs::msg::Odometry::ConstSharedPtr message) { on_odometry(*message); });
        origin_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
            if (initialized_ && !frame_changed_) {
                origin_pub_->publish(origin_message_);
            }
        });
    }

private:
    void on_odometry(const nav_msgs::msg::Odometry& message) {
        if (frame_changed_ || message.child_frame_id != odom_child_frame_ || message.header.frame_id.empty()) {
            return;
        }
        if (initialized_ && message.header.frame_id != world_frame_) {
            frame_changed_ = true;
            RCLCPP_ERROR(get_logger(), "Odometry frame changed; restart navigation to establish a new origin");
            return;
        }

        if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1000000000) {
            return;
        }
        const rclcpp::Time stamp(message.header.stamp, get_clock()->get_clock_type());
        const double age = (now() - stamp).seconds();
        tf2::Transform world_body;
        if (stamp.nanoseconds() <= 0 || age < -0.05 || age > max_age_ ||
            !local_safety::pose_to_transform(message.pose.pose, world_body)) {
            return;
        }

        tf2::Transform base_body;
        base_body.setIdentity();
        if (base_frame_ != odom_child_frame_) {
            try {
                tf2::fromMsg(tf_.lookupTransform(base_frame_, odom_child_frame_, tf2::TimePointZero).transform,
                             base_body);
            } catch (const tf2::TransformException&) {
                return;
            }
        }
        if (!local_safety::valid_mount_transform(base_body)) {
            return;
        }
        const tf2::Transform world_base = world_body * base_body.inverse();
        if (!initialized_) {
            initialize_origin(message.header.frame_id, world_base);
        }
        const auto navigation_base = navigation_from_world_ * world_base;
        geometry_msgs::msg::PoseStamped pose;
        pose.header = message.header;
        pose.header.frame_id = navigation_frame;
        const auto& position = navigation_base.getOrigin();
        pose.pose.position.x = position.x();
        pose.pose.position.y = position.y();
        pose.pose.position.z = position.z();
        pose.pose.orientation = tf2::toMsg(navigation_base.getRotation());
        pose_pub_->publish(pose);
    }

    void initialize_origin(const std::string& frame, const tf2::Transform& world_base) {
        double roll, pitch, yaw;
        world_base.getBasis().getRPY(roll, pitch, yaw);
        const auto& origin = world_base.getOrigin();
        tf2::Quaternion rotation;
        rotation.setRPY(0.0, 0.0, yaw);
        navigation_from_world_ = tf2::Transform(rotation, origin).inverse();
        origin_message_.data = nlohmann::json{
            {"frame", navigation_frame}, {"session_id", session_id_}, {"x", origin.x()},
            {"y", origin.y()}, {"z", origin.z()}, {"yaw", yaw},
        }.dump();
        world_frame_ = frame;
        initialized_ = true;
        origin_pub_->publish(origin_message_);
    }

    tf2_ros::Buffer tf_;
    tf2_ros::TransformListener listener_;
    const std::string session_id_;
    std::string odom_child_frame_, base_frame_, world_frame_;
    double max_age_;
    bool initialized_{false};
    bool frame_changed_{false};
    tf2::Transform navigation_from_world_;
    std_msgs::msg::String origin_message_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr origin_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr origin_timer_;
};

} // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<NavigationOriginNode>());
    rclcpp::shutdown();
    return 0;
}
