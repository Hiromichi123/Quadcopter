#pragma once

#include <functional>
#include <mutex>
#include <stdexcept>
#include <utility>
#include "core/layer1_hal/i_command_publisher.hpp"
#include "core/layer1_hal/i_dvs_avoid_provider.hpp"
#include "core/layer1_hal/i_state_provider.hpp"
#include "core/layer1_hal/i_vision_provider.hpp"

namespace core {

// Transport callbacks supply independent, timestamped samples. Command sinks
// run on the control thread, never under the sample lock.
class DroneHAL final : public IStateProvider, public ICommandPublisher,
                       public IVisionProvider, public IDvsAvoidProvider {
public:
    using VelocitySink = std::function<void(const Velocity&)>;
    using PositionSink = std::function<void(const Target&)>;
    explicit DroneHAL(VelocitySink velocity, PositionSink position = {}, bool planar = false)
        : velocity_(std::move(velocity)), position_(std::move(position)), planar_(planar) {
        if (!velocity_) throw std::invalid_argument("velocity sink required");
    }

    void update(LocalizationContext sample) { store(localization_, std::move(sample)); }
    void update(VisionContext sample) { store(vision_, std::move(sample)); }
    void update(DvsAvoidanceContext sample) { store(avoidance_, std::move(sample)); }

    std::optional<LocalizationContext> get_localization_context() const override {
        std::lock_guard lock(mutex_);
        return localization_;
    }
    std::optional<VisionContext> get_vision_context() const override {
        std::lock_guard lock(mutex_);
        return vision_;
    }
    std::optional<DvsAvoidanceContext> get_dvs_avoidance_context(
        std::chrono::nanoseconds max_age) const override {
        std::lock_guard lock(mutex_);
        if (!avoidance_) return {};
        const auto age = std::chrono::steady_clock::now() - avoidance_->timing.received_at;
        if (age < decltype(age)::zero() || age > max_age) return {};
        return avoidance_;
    }

    bool uses_planar_position_control() const override { return planar_; }
    void publish_velocity(const Velocity& v) override { velocity_(v); }
    void publish_position(const Target& t) override {
        if (!position_) throw std::logic_error("position sink unavailable, use velocity PID");
        position_(t);
    }

private:
    template<class Sample>
    void store(std::optional<Sample>& slot, Sample sample) {
        std::lock_guard lock(mutex_);
        if (!slot || sample.timing.received_at >= slot->timing.received_at)
            slot = std::move(sample);
    }
    mutable std::mutex mutex_;
    std::optional<LocalizationContext> localization_;
    std::optional<VisionContext> vision_;
    std::optional<DvsAvoidanceContext> avoidance_;
    VelocitySink velocity_;
    PositionSink position_;
    bool planar_;
};

} // namespace core
