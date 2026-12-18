#include "ros_action_step_executor.hpp"

#include <algorithm>

namespace mission_runner {

bool RosActionStepExecutor::find_and_hold(const core::VisualStep& step, const std::string& id,
                                          Clock::time_point deadline) {
    using namespace std::chrono;
    std::optional<core::Instance> previous;
    std::optional<core::VisualServo> controller;
    unsigned search_frames = 3, misses = 0, pulse = 0, holds = 0;
    bool holding = false, latch_pending = false;
    bool pending_selection = false;
    std::int64_t stamp = 0;

    // A successful hold stays latched during inference. Never equate a zero
    // velocity command or an accepted goal with a confirmed position hold.
    auto latch = [&](float stable_sec, Clock::time_point until) {
        const auto wait = duration_cast<Clock::duration>(duration<double>(stable_sec + 2.0));
        until = std::min(until, Clock::now() + wait);
        if (until <= Clock::now()) throw MissionFailure("STEP_TIMEOUT", "No time for hold");
        latch_pending = true;
        if (!hold(id + "/hold/" + std::to_string(++holds), stable_sec, until)) {
            throw MissionFailure("HOLD_FAILED", "Position hold not confirmed");
        }
        latch_pending = false;
        holding = true;
    };

    try {
        supervisor_.event("searching", "SEARCH_STARTED", "Observe current field of view");
        while (Clock::now() < deadline) {
            auto scene = observe(step, std::max(stamp, node_->now().nanoseconds()), deadline);
            stamp = scene.stamp_ns;
            if (scene.frame != camera_.frame || scene.width != unsigned(camera_.width) ||
                scene.height != unsigned(camera_.height)) {
                throw MissionFailure("WRONG_CAMERA", "Unexpected calibrated stream");
            }
            if (!previous) {
                if (scene.matches.empty()) {
                    if (--search_frames) continue;
                    throw MissionFailure("SEARCH_EXHAUSTED", "No match in search window");
                }
                if (step.target.select == core::Selection::Unique && scene.matches.size() > 1) {
                    if (!holding) latch(0.2f, deadline);
                    const auto index = supervisor_.select_target(step.target, scene, deadline);
                    previous = scene.matches.at(index);
                    pending_selection = true;
                    // IDs refer only to this request. Associate on a new frame after the reply.
                    continue;
                }
                previous = core::select_target(scene, step.target.select);
                supervisor_.event("tracking", "TARGET_ACQUIRED", "C++ target selection");
            } else {
                const auto* matched = core::associate_target(*previous, scene, servo_.max_jump);
                if (!matched) {
                    if (pending_selection) {
                        throw MissionFailure("STALE_TARGET", "Selected candidate cannot be confirmed");
                    }
                    if (!misses) {
                        supervisor_.event("recovering", "LOCAL_RECOVERY", "Hold and check two fresh frames");
                        if (!holding) latch(0.2f, deadline);
                        controller.reset();
                    }
                    if (++misses <= 2) continue;
                    supervisor_.event("holding", "RECOVERY_FAILED", "No local association, hold confirmed");
                    search_frames = supervisor_.replan(step.target, deadline);
                    previous.reset();
                    misses = 0;
                    supervisor_.event("searching", "SEARCH_RESTARTED", "Execute validated search plan");
                    continue;
                }
                previous = *matched;
                if (pending_selection) supervisor_.event("tracking", "TARGET_CONFIRMED", "Fresh association");
                if (misses) supervisor_.event("tracking", "LOCAL_RECOVERED", "Resume with reset controller");
                pending_selection = false;
                misses = 0;
            }

            if (!controller) controller.emplace(camera_, servo_, core::Selection::Unique, false);
            scene.matches = {*previous};
            const auto command = controller->update(scene);
            if (!command) {
                latch(step.hold_sec, deadline);
                return true;
            }
            holding = false;
            if (!dispatch(*command, id + "/align/" + std::to_string(++pulse), deadline)) {
                throw MissionFailure("TRACKING_FAILED", "Velocity pulse failed");
            }
        }
        throw MissionFailure("STEP_TIMEOUT", "Find and hold timed out");
    } catch (...) {
        // On an observation/transport failure after motion, request a bounded
        // safety hold even if the task deadline expired. Never retry a failed latch.
        if (!holding && !latch_pending && pulse && rclcpp::ok()) {
            latch(0.2f, Clock::now() + seconds(2));
        }
        throw;
    }
}

} // namespace mission_runner
