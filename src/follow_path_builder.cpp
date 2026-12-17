// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "finenav_path_decorator/follow_path_builder.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "finenav_core/algo_register_macros.hpp"

namespace finenav_path_decorator {

void FollowPathBuilder::configure(const ConfigType& params)
{
    if (params.num_points < 2 || !std::isfinite(params.min_point_spacing) ||
        params.min_point_spacing < 0.0) {
        throw std::invalid_argument("FollowPathBuilder: invalid configuration");
    }
    params_ = params;
}

FollowPathBuilder::Result FollowPathBuilder::plan(const Context& ctx)
{
    if (ctx.ref_traj.poses.empty()) return std::nullopt;

    const auto& start = ctx.robot_state.pose;
    const auto& goal = ctx.ref_traj.poses.back();
    const double dx = goal.position.x - start.position.x;
    const double dy = goal.position.y - start.position.y;
    const double dz = goal.position.z - start.position.z;
    const double distance = std::hypot(dx, dy);

    finenav::core::OutputTrajectoryT<FollowPathBuilder> output;
    if (distance < 1e-3) {
        auto start_pose = start;
        start_pose.orientation = goal.orientation;
        output.poses.push_back(start_pose);
        output.poses.push_back(goal);
        return output;
    }

    std::size_t count = static_cast<std::size_t>(params_.num_points);
    if (params_.min_point_spacing > 0.0) {
        const double segments_needed = std::ceil(distance / params_.min_point_spacing);
        const double max_segments = static_cast<double>(params_.num_points - 1);
        if (segments_needed < max_segments) {
            count = static_cast<std::size_t>(std::max(2.0, segments_needed + 1.0));
        }
    }

    const double yaw = std::atan2(dy, dx);
    geometry_msgs::msg::Quaternion orientation;
    orientation.z = std::sin(yaw * 0.5);
    orientation.w = std::cos(yaw * 0.5);
    output.poses.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(count - 1);
        geometry_msgs::msg::Pose pose;
        pose.position.x = start.position.x + t * dx;
        pose.position.y = start.position.y + t * dy;
        pose.position.z = start.position.z + t * dz;
        pose.orientation = orientation;
        output.poses.push_back(pose);
    }
    return output;
}

}  // namespace finenav_path_decorator

FINENAV_REGISTER_PLANNER(finenav_path_decorator::FollowPathBuilder, follow_path_builder)
