#pragma once

#include <cmath>

#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Transform.h>

namespace local_safety {

inline bool finite_vector(const tf2::Vector3& value) {
    return std::isfinite(value.x()) && std::isfinite(value.y()) && std::isfinite(value.z());
}

inline bool pose_to_transform(const geometry_msgs::msg::Pose& pose, tf2::Transform& out) {
    const tf2::Vector3 position(pose.position.x, pose.position.y, pose.position.z);
    tf2::Quaternion orientation(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
    if (!finite_vector(position) || std::abs(position.x()) > 100000 ||
        std::abs(position.y()) > 100000 || std::abs(position.z()) > 100000 ||
        !std::isfinite(orientation.length2()) || orientation.length2() < 1e-12) {
        return false;
    }
    orientation.normalize();
    out = tf2::Transform(orientation, position);
    return true;
}

inline bool valid_mount_transform(const tf2::Transform& transform) {
    const auto length_sq = transform.getRotation().length2();
    return finite_vector(transform.getOrigin()) && transform.getOrigin().length() <= 2.0 &&
           std::isfinite(length_sq) && std::abs(length_sq - 1.0) <= 1e-3;
}

} // namespace local_safety
