// Gazebo Classic MID-360. Static room/rack boxes and an optional moving deck.
#include "packets.hpp"
#include <algorithm>
#include <cstring>
#include <deque>
#include <gazebo/common/Events.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <random>
#include <sstream>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace gazebo {
using Vec = ignition::math::Vector3d;
using Quat = ignition::math::Quaterniond;
struct Box {
  Vec lo, hi;
};

class SimMid360 final : public ModelPlugin {
  physics::ModelPtr model;
  event::ConnectionPtr tick;
  std::vector<Box> boxes, deckBoxes;
  physics::ModelPtr cart;
  std::vector<mid::Point> scan;
  std::mt19937 rng{360};
  std::normal_distribution<double> normal{0, 1};
  int fd = -1;
  uint64_t next = 0, prev = 0, index = 0;
  Vec vprev, wprev, pprev, lastSampleV;
  Quat qprev;
  std::deque<Vec> rateHistory, accelHistory;
  // 40 ms anti-alias filter suppresses ground-contact chatter at the 250 Hz ODE
  // step.
  Vec filter(std::deque<Vec> &history, Vec sample) {
    history.push_back(sample);
    if (history.size() > 8)
      history.pop_front();
    Vec sum(0, 0, 0);
    for (const auto &m : history)
      sum += m;
    return sum / double(history.size());
  }
  Vec lidarOffset, imuOffset;
  Quat bodyFromSensor;

  // A send timeout ends the sensor stream. Never delay simulation indefinitely.
  void sendall(const void *buf, size_t count) {
    auto src = static_cast<const char *>(buf);
    while (count) {
      auto n = ::send(fd, src, count, MSG_NOSIGNAL);
      if (n < 0 && errno == EINTR)
        continue;
      if (n <= 0) {
        gzerr << "MID360 stream closed\n";
        ::close(fd);
        fd = -1;
        return;
      }
      src += n;
      count -= n;
    }
  }
  static double trace(const std::vector<Box> &surfaces, const Vec &o,
                      const Vec &d, double hit = 40.0) {
    const Vec inv(1. / d.X(), 1. / d.Y(), 1. / d.Z());
    for (const auto &box : surfaces) {
      double t0 = 0.1, t1 = hit;
      for (int i = 0; i < 3; i++) {
        double a = (box.lo[i] - o[i]) * inv[i], b = (box.hi[i] - o[i]) * inv[i];
        if (a > b)
          std::swap(a, b);
        t0 = std::max(a, t0);
        t1 = std::min(b, t1);
        if (t0 > t1)
          break;
      }
      if (t0 <= t1)
        hit = t0;
    }
    return hit;
  }
  void rays(const Vec &pos, const Quat &q, const Vec &v, const Vec &omega) {
    // Snapshot the actual moving link once per 5 ms packet. Rays in the deck's
    // local coordinates see its physical chassis and landing pad at any yaw.
    if (!deckBoxes.empty() && !cart)
      cart = model->GetWorld()->ModelByName("cart_A");
    ignition::math::Pose3d deck;
    Vec deckV;
    if (cart) {
      deck = cart->WorldPose();
      deckV = cart->WorldLinearVel();
    }
    // Two incommensurate sweeps approximate non-repetitive sampling. Integrate
    // the 5 ms firing interval at 5 us per return, not a single frozen cloud.
    for (int i = 0; i < 1000; i++) {
      double time = double(index * 1000 + i) / 200000.;
      double phase = 2 * M_PI * 286.39 * time;
      double az = 2 * M_PI * 10.061 * time + .54 * std::sin(phase);
      double el = (22.5 + 29.5 * std::cos(phase)) * M_PI / 180.;
      double dt = (i - 1000) * .000005;
      const double c = std::cos(el);
      Vec ray(c * std::cos(az), c * std::sin(az), std::sin(el));
      auto origin = pos + v * dt;
      Vec dir = q.RotateVector(ray + omega.Cross(ray) * dt);
      double r = trace(boxes, origin, dir);
      if (cart) {
        auto local = deck.Rot().RotateVectorReverse(origin - deck.Pos() - deckV * dt);
        r = trace(deckBoxes, local, deck.Rot().RotateVectorReverse(dir), r);
      }
      if (r >= 40.) {
        scan.push_back({0, 0, 0});
        continue;
      }
      auto p = ray * (r + .012 * normal(rng));
      scan.push_back({float(p.X()), float(p.Y()), float(p.Z())});
    }
  }
  void update(const common::UpdateInfo &info) {
    if (fd < 0)
      return;
    const auto now = uint64_t(info.simTime.sec) * 1000000000ULL +
                     uint64_t(info.simTime.nsec);
    if (now < 1000000000ULL)
      return;
    const auto pose = model->WorldPose();
    auto q = pose.Rot() * bodyFromSensor;
    Vec omega = model->WorldAngularVel(), vel = model->WorldLinearVel();
    const auto lidarArm = pose.Rot().RotateVector(lidarOffset);
    const auto imuArm = pose.Rot().RotateVector(imuOffset);
    Vec vi = vel + omega.Cross(imuArm);
    Vec origin = pose.Pos() + lidarArm;
    if (!prev) {
      next = now + mid::imu_ns;
      lastSampleV = vi;
    } else if (now >= next && now > prev) {
      double f = double(next - prev) / double(now - prev);
      auto qi = Quat::Slerp(f, qprev, q, true);
      Vec sampleV = vprev + (vi - vprev) * f;
      auto acc = qi.RotateVectorReverse(
          (sampleV - lastSampleV) * (200. / 9.81) + Vec(0, 0, 1));
      lastSampleV = sampleV;
      Vec w = qi.RotateVectorReverse(wprev + (omega - wprev) * f);
      auto sensor = pprev + (origin - pprev) * f;
      auto filteredAcc = filter(accelHistory, acc);
      auto filteredGyro = filter(rateHistory, w);
      if (accelHistory.size() == 8) {
        rays(sensor, qi, vel + omega.Cross(lidarArm), w);
        auto perturb = [&](Vec v, double sd) {
          return mid::Point{float(v.X() + sd * normal(rng)),
                            float(v.Y() + sd * normal(rng)),
                            float(v.Z() + sd * normal(rng))};
        };
        mid::Sample msg{next, perturb(filteredAcc, .0015),
                        perturb(filteredGyro, .00055),
                        uint32_t(scan.size() == mid::points ? mid::points : 0),
                        mid::signature};
        sendall(&msg, sizeof(msg));
        if (msg.count && fd >= 0) {
          sendall(scan.data(), scan.size() * sizeof(scan.front()));
          scan.clear();
        }
        index++;
      }
      next += mid::imu_ns;
    }
    prev = now;
    vprev = vi;
    wprev = omega;
    qprev = q;
    pprev = origin;
  }

public:
  ~SimMid360() override {
    tick.reset();
    if (fd >= 0)
      ::close(fd);
  }
  void Load(physics::ModelPtr m, sdf::ElementPtr sdf) override {
    model = m;
    if (sdf->HasElement("mount_rpy")) {
      bodyFromSensor = Quat(sdf->Get<Vec>("mount_rpy"));
      lidarOffset = sdf->Get<Vec>("lidar_offset");
      imuOffset = sdf->Get<Vec>("imu_offset");
    } else {
      // Existing standalone Point-LIO scenes only specify optical height.
      const double h = sdf->Get<double>("height");
      lidarOffset.Set(0, 0, h);
      imuOffset.Set(.011, .02329, h - .04412);
    }
    auto readBoxes = [&](const char *name, std::vector<Box> &out) {
      std::istringstream src(sdf->Get<std::string>(name));
      Box b;
      while (src >> b.lo.X() >> b.lo.Y() >> b.lo.Z() >> b.hi.X() >> b.hi.Y() >>
             b.hi.Z())
        out.push_back(b);
    };
    readBoxes("boxes", boxes);
    if (sdf->HasElement("deck_boxes"))
      readBoxes("deck_boxes", deckBoxes);
    scan.reserve(mid::points);
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    auto path = sdf->Get<std::string>("endpoint");
    if (path.size() >= sizeof(a.sun_path) || boxes.empty())
      throw std::runtime_error("Invalid MID360 setup");
    std::memcpy(a.sun_path, path.c_str(), path.size() + 1);
    fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0 ||
        ::connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) < 0)
      throw std::runtime_error("MID360 socket unavailable");
    timeval tv{0, 150000};
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    gzmsg << "MID360: " << boxes.size()
          << " surfaces, 200k points/s, IMU 200 Hz\n";
    tick = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &i) { update(i); });
  }
};
GZ_REGISTER_MODEL_PLUGIN(SimMid360)
} // namespace gazebo
