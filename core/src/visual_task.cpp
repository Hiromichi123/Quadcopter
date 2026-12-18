#include "core/visual_task.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace core {

void CameraModel::validate() const {
    if (frame.empty() || width <= 0 || height <= 0 || !std::isfinite(fx) || !std::isfinite(fy) ||
        fx <= 0 || fy <= 0 || !(cx >= 0 && cx < width && cy >= 0 && cy < height)) {
        throw std::runtime_error("configure calibrated vision camera frame, size and intrinsics");
    }
}

void ServoConfig::validate() const {
    if (!std::isfinite(kp + ki + kd) || kp <= 0 || ki < 0 || kd < 0 ||
        !(max_speed > 0 && max_speed <= 1 && pulse_sec >= 0.02 && pulse_sec <= 0.5 &&
          tolerance > 0 && tolerance < 0.25 && max_jump > 0 && max_jump < 0.5 &&
          max_age_sec > 0 && max_age_sec <= 5 && stable_frames >= 2 && stable_frames <= 100)) {
        throw std::runtime_error("invalid visual servo parameters");
    }
}

Instance measure_mask(const std::vector<std::uint32_t>& runs, unsigned width, unsigned height,
                      double aim_x, double aim_y) {
    const auto pixels = std::uint64_t(width) * height;
    if (!pixels || pixels > UINT32_MAX || runs.empty() || runs.size() % 2) {
        throw std::runtime_error("invalid mask dimensions or run count");
    }
    Instance item;
    item.left = width;
    item.top = height;
    double sx = 0, sy = 0;
    std::uint64_t end = 0;
    for (std::size_t i = 0; i < runs.size(); i += 2) {
        const auto start = runs[i], count = runs[i + 1];
        const auto x = start % width, y = start / width;
        if (start < end || y >= height || count == 0 || count > width - x) {
            throw std::runtime_error("overlapping or out-of-bounds mask runs");
        }
        end = std::uint64_t(start) + count;
        item.area += count;
        item.left = std::min(item.left, x);
        item.right = std::max(item.right, x + count - 1);
        item.top = std::min(item.top, y);
        item.bottom = std::max(item.bottom, y);
        sx += count * (x + (count - 1) / 2.0);
        sy += double(count) * y;
        if (std::round(aim_y) == y && std::round(aim_x) >= x && std::round(aim_x) < x + count) {
            item.covers_aim = true;
        }
    }
    item.x = sx / item.area;
    item.y = sy / item.area;
    return item;
}

const Instance& select_target(const SceneContext& scene, Selection selector) {
    if (scene.matches.empty()) throw std::runtime_error("no matching instance");
    if (scene.matches.size() == 1) return scene.matches.front();
    const auto score = [&](const Instance& item) -> double {
        switch (selector) {
            case Selection::Leftmost: return -item.x;
            case Selection::Rightmost: return item.x;
            case Selection::Largest: return item.area;
            case Selection::NearestCenter:
                return -std::hypot(item.x - (scene.width - 1) / 2.0, item.y - (scene.height - 1) / 2.0);
            default: throw std::runtime_error("multiple targets require an explicit selector");
        }
    };
    const auto best = std::max_element(scene.matches.begin(), scene.matches.end(),
        [&](const Instance& a, const Instance& b) { return score(a) < score(b); });
    for (const auto& item : scene.matches) {
        if (&item != &*best && std::abs(score(item) - score(*best)) < 1e-6) {
            throw std::runtime_error("ambiguous target selection");
        }
    }
    return *best;
}

VisualServo::VisualServo(CameraModel camera, ServoConfig config, Selection selector, bool landing)
    : camera_(std::move(camera)), config_(config), selector_(selector), landing_(landing) {
    camera_.validate();
    config_.validate();
}

double VisualServo::Axis::update(double error, double dt, const ServoConfig& config) {
    const double derivative = dt > 0 ? (error - last_error) / dt : 0;
    last_error = error;
    const double next = integral + error * dt;
    const double raw = config.kp * error + config.ki * next + config.kd * derivative;
    if (!std::isfinite(raw)) throw std::runtime_error("invalid PID output");
    if (std::abs(raw) <= config.max_speed || error * raw < 0) integral = next;
    return std::clamp(raw, -config.max_speed, config.max_speed);
}

const Instance* associate_target(const Instance& previous, const SceneContext& scene, double max_jump) {
    const Instance* current = nullptr;
    for (const auto& item : scene.matches) {
        const double distance = std::hypot((item.x - previous.x) / scene.width,
                                           (item.y - previous.y) / scene.height);
        const double ratio = double(item.area) / previous.area;
        if (distance > max_jump || ratio < 0.5 || ratio > 2) continue;
        if (current) throw std::runtime_error("ambiguous target association");
        current = &item;
    }
    return current;
}

std::optional<TrackVelocityStep> VisualServo::update(const SceneContext& scene) {
    if (scene.frame != camera_.frame || scene.width != unsigned(camera_.width) ||
        scene.height != unsigned(camera_.height) || scene.stamp_ns <= stamp_) {
        throw std::runtime_error("unexpected camera stream or repeated frame");
    }
    const double dt = last_ ? (scene.stamp_ns - stamp_) * 1e-9 : 0;
    if (dt > config_.max_age_sec + config_.pulse_sec) throw std::runtime_error("tracking gap too long");
    const auto* current = last_ ? associate_target(*last_, scene, config_.max_jump)
                                : &select_target(scene, selector_);
    if (!current) throw std::runtime_error("tracked instance lost");
    last_ = *current;
    stamp_ = scene.stamp_ns;
    const double forward = (camera_.cy - current->y) / camera_.fy;
    const double left = (camera_.cx - current->x) / camera_.fx;
    if (std::hypot(forward, left) <= config_.tolerance) {
        forward_ = {};
        left_ = {};
        if (landing_ && (!current->covers_aim || !current->left || !current->top ||
                         current->right + 1 == scene.width || current->bottom + 1 == scene.height)) {
            throw std::runtime_error("landing mask clipped or aim outside mask");
        }
        if (++stable_ >= config_.stable_frames) return std::nullopt;
        return TrackVelocityStep{{}, float(config_.pulse_sec)};
    }
    const double elapsed = stable_ ? 0 : dt;
    stable_ = 0;
    const double vx = forward_.update(forward, elapsed, config_);
    const double vy = left_.update(left, elapsed, config_);
    const double scale = std::max(1.0, std::hypot(vx, vy) / config_.max_speed);
    Velocity velocity;
    velocity.vx = float(vx / scale);
    velocity.vy = float(vy / scale);
    return TrackVelocityStep{velocity, float(config_.pulse_sec)};
}

std::array<GoToTargetStep, 3> plan_bypass(const Instance& marker, const CameraModel& camera,
                                        const Target& pose, double ground_z, const VisualStep& step) {
    camera.validate();
    const double height = pose.z - ground_z;
    if (!std::isfinite(height) || height <= 0 || !std::isfinite(pose.x) ||
        !std::isfinite(pose.y) || !std::isfinite(pose.yaw) || !marker.left || !marker.top ||
        marker.right + 1 >= unsigned(camera.width) || marker.bottom + 1 >= unsigned(camera.height)) {
        throw std::runtime_error("invalid altitude, pose or clipped landmark");
    }
    // Impose clearance around the projected mask bounds on the ground plane.
    const double near_edge = (camera.cy - marker.bottom) * height / camera.fy;
    const double beyond = (camera.cy - marker.top) * height / camera.fy + step.clearance_m;
    if (near_edge <= step.clearance_m) throw std::runtime_error("insufficient lead distance for bypass");
    const double lateral = step.pass_right
        ? std::min(0.0, (camera.cx - marker.right) * height / camera.fx - step.clearance_m)
        : std::max(0.0, (camera.cx - marker.left) * height / camera.fx + step.clearance_m);
    const auto waypoint = [&](double forward, double left) {
        Target target = pose;
        target.x += float(forward * std::cos(pose.yaw) - left * std::sin(pose.yaw));
        target.y += float(forward * std::sin(pose.yaw) + left * std::cos(pose.yaw));
        if (!std::isfinite(target.x) || !std::isfinite(target.y)) throw std::runtime_error("invalid waypoint");
        return GoToTargetStep{target, step.timeout_sec, std::min(0.3f, step.timeout_sec)};
    };
    return {waypoint(0, lateral), waypoint(beyond, lateral), waypoint(beyond, 0)};
}

} // namespace core
