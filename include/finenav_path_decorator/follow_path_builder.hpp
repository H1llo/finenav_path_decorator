// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <optional>

#include "finenav_core/plugin_planner.hpp"
#include "finenav_path_decorator/follow_path_builder_params.hpp"

namespace finenav_path_decorator {

/// Map-independent planner that generates a linearly interpolated straight-line
/// reference trajectory from the current robot pose to the latest follow target.
class FollowPathBuilder {
public:
    using ConfigType = follow_path_builder::Params;
    using Context = finenav::core::PlanningContext<FollowPathBuilder>;
    static constexpr finenav::core::IOProfile InputProfile{.pose = true};
    static constexpr finenav::core::IOProfile OutputProfile{.pose = true};
    using Result = std::optional<finenav::core::Trajectory<OutputProfile>>;

    void configure(const ConfigType& params);
    void reset() {}
    Result plan(const Context& ctx);

private:
    ConfigType params_;
};

}  // namespace finenav_path_decorator
