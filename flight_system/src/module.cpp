#include <array>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include "core/layer4_system/flight_system.hpp"
#include "core/layer1_hal/drone_hal.hpp"

namespace py = pybind11;
using namespace core;

namespace {
using Pose = std::array<float, 4>;
using Vec3 = std::array<float, 3>;
using Ns = std::int64_t;

FlightSystem::Time time_point(Ns ns) {
    if (ns < 0) throw std::invalid_argument("negative monotonic time");
    return FlightSystem::Time(std::chrono::nanoseconds(ns));
}

Target target(Pose p) { return {p[0], p[1], p[2], p[3]}; }

// The adapter supplies one measured state and consumes one world velocity per tick.
class Session {
    Velocity output_{};
    DroneHAL hal_{[this](const Velocity& v) { output_ = v; }};
public:
    FlightSystem system;
    Session(float kp, float kd, float horizontal, float vertical, float yaw_gain, float angular)
        : system(hal_, hal_, {{{kp, 0, kd, 0, horizontal}, {1, 0, 0, 0, vertical},
                                {yaw_gain, 0, 0, 0, angular}}, .075f, .08f, .10f, .5}) {
        if (!(horizontal > 0 && vertical > 0 && angular > 0))
            throw std::invalid_argument("velocity limits must be positive");
    }
    Session(const Session&) = delete;

    py::tuple tick(Pose p, Vec3 v, Ns stamp, Ns now) {
        hal_.update(LocalizationContext{{p[0], p[1], p[2], v[0], v[1], v[2], 0, 0, p[3]},
                                          {time_point(stamp), {}}, "startup_navigation"});
        auto f = system.tick(time_point(now));
        if (f.status == ControlStatus::Timeout) throw std::runtime_error("control timeout");
        if (f.status != ControlStatus::Succeeded && f.status != ControlStatus::Running)
            throw std::runtime_error("invalid or stale localization");
        const auto& out = output_;
        return py::make_tuple(f.status == ControlStatus::Succeeded, f.stable_sec,
                              Pose{out.vx, out.vy, out.vz, out.yaw_rate});
    }
};
} // namespace

PYBIND11_MODULE(_flight, m) {
    py::class_<Session>(m, "FlightSystem")
        .def(py::init<float,float,float,float,float,float>(), py::arg("kp"), py::arg("kd"),
             py::arg("horizontal"), py::arg("vertical"), py::arg("yaw_gain"), py::arg("angular"))
        .def("takeoff", [](Session& s, Pose p, double timeout, Ns now) {
            s.system.takeoff(target(p), timeout, time_point(now));
        })
        .def("move", [](Session& s, Pose p, float timeout, float stable, Ns now) {
            s.system.move({target(p), timeout, stable}, time_point(now));
        })
        .def("track", [](Session& s, Pose v, float duration, Ns now) {
            s.system.track({{v[0], v[1], v[2], v[3]}, duration}, time_point(now));
        })
        .def("hold", [](Session& s, Pose p, double stable, Ns now) {
            s.system.hold(target(p), stable, time_point(now));
        })
        .def("maintain", [](Session& s, Pose p, double timeout, Ns now) {
            s.system.maintain(target(p), timeout, time_point(now));
        })
        .def("tick", &Session::tick)
        .def("land", [](Session& s) { s.system.land(); })
        .def("confirmed_landed", [](Session& s) { s.system.confirmed_landed(); })
        .def("abort", [](Session& s) { s.system.abort(); });
}
