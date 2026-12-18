#pragma once

#include "data/mission_context.hpp"

namespace mission_runner {

class IStepExecutor {
public:
    virtual ~IStepExecutor() = default;

    virtual void step_completed() {}
    virtual bool prepare(const MissionContext& context) = 0;
    virtual bool execute(const MissionContext& context) = 0;
};

inline bool run_mission(MissionContext& context, IStepExecutor& executor) {
    if (!executor.prepare(context)) {
        return false;
    }
    while (!context.complete()) {
        if (!executor.execute(context)) {
            return false;
        }
        context.advance();
        executor.step_completed();
    }
    return true;
}

} // namespace mission_runner
