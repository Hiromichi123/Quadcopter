// Publish the same sensor messages as livox_ros_driver2 and listen only to
// the local, unmodified pointlio_mapping odometry. Stdout is a private wire.
#include "packets.hpp"
#include <Eigen/Geometry>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

using Vec = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;
using Odom = nav_msgs::msg::Odometry;
using Imu = sensor_msgs::msg::Imu;
using Cloud = livox_ros_driver2::msg::CustomMsg;
constexpr int64_t epoch = 100000000000LL;
const Vec arm(.011, .02329,
              .063); // base_link -> MID IMU (m), consistent with mid360.yaml
struct Motion {
  double t;
  Vec acc, w;
};
Vec vector(mid::Point v) { return Vec(v.x, v.y, v.z); }
Quat rotation(const Vec &rv) {
  return rv.norm() < 1e-12
             ? Quat::Identity()
             : Quat(Eigen::AngleAxisd(rv.norm(), rv.normalized()));
}
struct State {
  double t = -1;
  Vec p = Vec::Zero(), v = Vec::Zero();
  Quat q = Quat::Identity();
};

class Bridge : public rclcpp::Node {
  rclcpp::Publisher<Cloud>::SharedPtr cloud;
  rclcpp::Publisher<Imu>::SharedPtr imu;
  rclcpp::Subscription<Odom>::SharedPtr odom;
  std::ofstream log{"raw-odom.csv"}, stats{"sensor-stats.csv"},
      rawImu{"imu.csv"};
  int anchors = 0;
  uint64_t frames = 0, samples = 0;
  State last;
  Vec origin = Vec::Zero();
  Quat orient = Quat::Identity();
  std::deque<Motion> history;
  void propagate(State &s, double upto) const {
    for (const auto &m : history) {
      if (m.t <= s.t || m.t > upto + 1e-6)
        continue;
      double dt = m.t - s.t;
      Vec a = (s.q * m.acc - Vec::UnitZ()) * 9.81;
      s.p += s.v * dt + .5 * a * dt * dt;
      s.v += a * dt;
      s.q = (s.q * rotation(m.w * dt)).normalized();
      s.t = m.t;
    }
  }
  void correction(const Odom &msg) {
    const auto &po = msg.pose.pose;
    const auto &u = po.orientation;
    double t = (rclcpp::Time(msg.header.stamp).nanoseconds() - epoch) * 1.e-9;
    Vec pos(po.position.x, po.position.y, po.position.z);
    Quat q(u.w, u.x, u.y, u.z);
    if (!pos.allFinite() || !std::isfinite(q.norm()) ||
        std::abs(q.norm() - 1) > .01)
      throw std::runtime_error("invalid odometry");
    if (history.empty() || t <= last.t || t > history.back().t + .02)
      return;
    log << std::setprecision(12) << t << ',' << pos.x() << ',' << pos.y() << ','
        << pos.z() << ',' << q.x() << ',' << q.y() << ',' << q.z() << ','
        << q.w() << std::endl;
    if (anchors < 12) {
      anchors++;
      origin += (pos - origin) / anchors;
      orient = orient.slerp(1. / anchors, q).normalized();
      if (anchors < 12)
        return;
    }
    // The aircraft starts stationary and level at the marked A9B1 heading.
    State s;
    s.t = t;
    s.p = orient.conjugate() * (pos - origin);
    s.q = (orient.conjugate() * q).normalized();
    if (last.t >= 0) {
      const double dt = t - last.t;
      if (dt > .4 || (s.p - last.p).norm() > .35)
        throw std::runtime_error("Point-LIO track discontinuity");
      State pred = last;
      propagate(pred, t);
      // Point-LIO's nav_msgs/Odometry does not fill twist. Correct the
      // IMU-propagated velocity with each observed position increment.
      const Vec residual = s.p - pred.p;
      s.v = pred.v + .24 * residual / dt;
      s.p = pred.p + .65 * residual;
    }
    last = s;
  }

public:
  Bridge() : Node("quad_livox_sim") {
    auto qos = rclcpp::SensorDataQoS();
    imu = create_publisher<Imu>("/drone/livox/imu", qos);
    cloud = create_publisher<Cloud>("/drone/livox/lidar", qos);
    odom = create_subscription<Odom>("/drone/aft_mapped_to_init", 10,
                                     [this](const Odom &m) { correction(m); });
    log << "t,x,y,z,qx,qy,qz,qw\n";
    stats << "t,imu,frames,points,odom_age\n";
  }
  bool process() {
    mid::Sample sample;
    if (!std::cin.read(reinterpret_cast<char *>(&sample), sizeof sample))
      return false;
    if (sample.magic != mid::signature ||
        sample.count != ((samples + 1) % 20 == 0 ? mid::points : 0))
      throw std::runtime_error("broken sensor stream");
    double t = sample.time_ns * 1e-9;
    if (!history.empty() && std::abs(t - history.back().t - .005) > .00001)
      throw std::runtime_error("bad clock");
    history.push_back({t, vector(sample.acc_g), vector(sample.gyro)});
    rawImu << std::setprecision(11) << t << " "
           << history.back().acc.transpose() << " "
           << history.back().w.transpose() << "\n";
    if (history.size() > 150)
      history.pop_front();
    samples++;
    Imu m;
    m.header.stamp = rclcpp::Time(int64_t(sample.time_ns) + epoch);
    m.header.frame_id = "drone/livox_frame";
    m.orientation_covariance[0] = -1;
    m.linear_acceleration.x = sample.acc_g.x;
    m.linear_acceleration.y = sample.acc_g.y;
    m.linear_acceleration.z = sample.acc_g.z;
    m.angular_velocity.x = sample.gyro.x;
    m.angular_velocity.y = sample.gyro.y;
    m.angular_velocity.z = sample.gyro.z;
    imu->publish(m);
    if (sample.count) {
      std::vector<mid::Point> pts(sample.count);
      if (!std::cin.read(reinterpret_cast<char *>(pts.data()),
                         pts.size() * sizeof(mid::Point)))
        return false;
      Cloud c;
      c.header.frame_id = m.header.frame_id;
      c.timebase = epoch + sample.time_ns - mid::scan_ns;
      c.header.stamp = rclcpp::Time(int64_t(c.timebase));
      c.points.reserve(pts.size());
      for (unsigned i = 0; i < pts.size(); i++) {
        const auto &v = pts[i];
        if (!v.x && !v.y && !v.z)
          continue;
        auto &p = c.points.emplace_back();
        p.x = v.x;
        p.y = v.y;
        p.z = v.z;
        p.offset_time = i * 5000;
        p.line = i % 4;
        p.tag = 0x10;
        p.reflectivity = 90;
      }
      c.point_num = c.points.size();
      if (c.point_num < 1000)
        throw std::runtime_error("too few returns");
      cloud->publish(c);
      stats << std::setprecision(10) << t << ',' << samples << ',' << ++frames
            << ',' << c.point_num << ',' << (last.t < 0 ? -1 : t - last.t)
            << std::endl;
      if (frames == 40) {
        std::ofstream dump("sample.xyz");
        for (auto &p : c.points)
          dump << p.x << ' ' << p.y << ' ' << p.z << '\n';
      }
    }
    return true;
  }
  void output() {
    if (last.t < 0 || samples % 4 || history.back().t - last.t > .3)
      return;
    auto s = last;
    propagate(s, history.back().t);
    Vec p = s.p + arm - s.q * arm;
    Vec v = s.v - s.q * (history.back().w.cross(arm));
    const auto R = s.q.toRotationMatrix();
    double roll = atan2(R(2, 1), R(2, 2)),
           pitch = asin(std::clamp(-R(2, 0), -1., 1.)),
           yaw = atan2(R(1, 0), R(0, 0));
    if (!p.allFinite() || !v.allFinite() || !R.allFinite())
      throw std::runtime_error("bad propagation");
    std::cout << std::setprecision(11) << "LIO " << s.t << ' ' << last.t << ' '
              << p.transpose() << ' ' << v.transpose() << ' ' << roll << ' '
              << pitch << ' ' << yaw << std::endl;
  }
};

int main(int argc, char **argv) {
  std::ios_base::sync_with_stdio(false);
  std::cin.tie(nullptr);
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Bridge>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  while (rclcpp::ok() && node->process()) {
    exec.spin_some();
    node->output();
  }
  rclcpp::shutdown();
}
