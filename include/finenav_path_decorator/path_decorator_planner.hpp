// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "finenav_core/plugin_planner.hpp"
#include "finenav_path_decorator/path_decorator_params.hpp"

namespace finenav::viz {
class FineNavVisualizer;
}

namespace finenav_path_decorator {

/// Map-independent reference path post-processor applying nearest-point seeking,
/// anchored Laplacian smoothing, arc-length trimming, and optional yaw recomputation.
class PathDecoratorPlanner {
public:
    using ConfigType = path_decorator::Params;
    using Context = finenav::core::PlanningContext<PathDecoratorPlanner>;
    static constexpr finenav::core::IOProfile InputProfile{.pose = true};
    static constexpr finenav::core::IOProfile OutputProfile{.pose = true};
    using Result = std::optional<finenav::core::Trajectory<OutputProfile>>;

    void configure(const ConfigType& params);
    void reset() {}
    void setVisualizer(const finenav::viz::FineNavVisualizer& visualizer);
    Result plan(const Context& ctx);

private:
    static void recomputeOrientations(std::vector<geometry_msgs::msg::Pose>& poses);
    void visualize(const std::vector<geometry_msgs::msg::Pose>& poses,
                   const std::string& topic) const;

    ConfigType params_;
    std::shared_ptr<finenav::viz::FineNavVisualizer> visualizer_;
};

}  // namespace finenav_path_decorator
