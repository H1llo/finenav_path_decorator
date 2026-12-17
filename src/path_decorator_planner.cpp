// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "finenav_path_decorator/path_decorator_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

#include <Eigen/Core>

#include "finenav_core/algo_register_macros.hpp"
#include "finenav_visualizer/color.hpp"
#include "finenav_visualizer/finenav_visualizer.hpp"
#include "finenav_visualizer/marker_viz.hpp"

namespace finenav_path_decorator {
namespace {

bool finite(double value)
{
    return std::isfinite(value);
}

}  // namespace

void PathDecoratorPlanner::configure(const ConfigType& params)
{
    if (!finite(params.smooth_data_weight) || params.smooth_data_weight <= 0.0 ||
        !finite(params.smooth_weight) || params.smooth_weight < 0.0 ||
        !finite(params.smooth_tolerance) || params.smooth_tolerance <= 0.0 ||
        params.smooth_max_iterations <= 0 ||
        !finite(params.trim_distance_m) || params.trim_distance_m < 0.0 ||
        !finite(params.viz_z_offset)) {
        throw std::invalid_argument("PathDecoratorPlanner: invalid configuration");
    }
    params_ = params;
}

void PathDecoratorPlanner::setVisualizer(const finenav::viz::FineNavVisualizer& visualizer)
{
    visualizer_ = std::make_shared<finenav::viz::FineNavVisualizer>(visualizer);
}

PathDecoratorPlanner::Result PathDecoratorPlanner::plan(const Context& ctx)
{
    finenav::core::OutputTrajectoryT<PathDecoratorPlanner> result;
    const auto& ref = ctx.ref_traj.poses;
    if (ref.empty()) return result;

    std::size_t nearest = 0;
    double nearest_sq = std::numeric_limits<double>::infinity();
    const auto& robot = ctx.robot_state.pose.position;
    for (std::size_t i = 0; i < ref.size(); ++i) {
        const auto& p = ref[i].position;
        const double dx = p.x - robot.x;
        const double dy = p.y - robot.y;
        const double dz = params_.seek_use_2d ? 0.0 : p.z - robot.z;
        const double distance_sq = dx * dx + dy * dy + dz * dz;
        if (distance_sq < nearest_sq) {
            nearest_sq = distance_sq;
            nearest = i;
        }
    }

    result.poses.assign(ref.begin() + static_cast<std::ptrdiff_t>(nearest), ref.end());
    if (params_.smooth_enabled && result.poses.size() >= 3) {
        std::vector<std::array<double, 2>> original;
        original.reserve(result.poses.size());
        for (const auto& pose : result.poses) {
            original.push_back({pose.position.x, pose.position.y});
        }
        for (int iteration = 0; iteration < params_.smooth_max_iterations; ++iteration) {
            double total_change = 0.0;
            for (std::size_t i = 1; i + 1 < result.poses.size(); ++i) {
                auto& p = result.poses[i].position;
                const auto& before = result.poses[i - 1].position;
                const auto& after = result.poses[i + 1].position;
                const double next_x = p.x + params_.smooth_data_weight * (original[i][0] - p.x) +
                    params_.smooth_weight * (before.x + after.x - 2.0 * p.x);
                const double next_y = p.y + params_.smooth_data_weight * (original[i][1] - p.y) +
                    params_.smooth_weight * (before.y + after.y - 2.0 * p.y);
                total_change += std::abs(next_x - p.x) + std::abs(next_y - p.y);
                p.x = next_x;
                p.y = next_y;
            }
            if (total_change < params_.smooth_tolerance) break;
        }
    }

    visualize(result.poses, params_.viz_smooth_topic);

    if (params_.trim_distance_m > 0.0 && result.poses.size() > 1) {
        double distance = 0.0;
        std::size_t keep = 1;
        for (; keep < result.poses.size(); ++keep) {
            const auto& a = result.poses[keep - 1].position;
            const auto& b = result.poses[keep].position;
            const double segment = std::hypot(std::hypot(b.x - a.x, b.y - a.y), b.z - a.z);
            if (distance + segment > params_.trim_distance_m) break;
            distance += segment;
        }
        result.poses.resize(keep);
    }

    if (params_.recompute_orientations && result.poses.size() >= 2) {
        recomputeOrientations(result.poses);
    }
    visualize(result.poses, params_.viz_trimmed_topic);
    return result;
}

void PathDecoratorPlanner::recomputeOrientations(std::vector<geometry_msgs::msg::Pose>& poses)
{
    for (std::size_t i = 0; i < poses.size(); ++i) {
        std::size_t a = i;
        std::size_t b = i;
        for (std::size_t j = i + 1; j < poses.size(); ++j) {
            const auto& p = poses[j].position;
            const auto& q = poses[i].position;
            if (std::hypot(p.x - q.x, p.y - q.y) > 1e-12) {
                a = i;
                b = j;
                break;
            }
        }
        if (a == b) {
            for (std::size_t j = i; j > 0; --j) {
                const auto& p = poses[j].position;
                const auto& q = poses[j - 1].position;
                if (std::hypot(p.x - q.x, p.y - q.y) > 1e-12) {
                    a = j - 1;
                    b = j;
                    break;
                }
            }
        }
        if (a == b) continue;
        const auto& p = poses[a].position;
        const auto& q = poses[b].position;
        const double yaw = std::atan2(q.y - p.y, q.x - p.x);
        auto& orientation = poses[i].orientation;
        orientation.x = 0.0;
        orientation.y = 0.0;
        orientation.z = std::sin(yaw * 0.5);
        orientation.w = std::cos(yaw * 0.5);
    }
}

void PathDecoratorPlanner::visualize(
    const std::vector<geometry_msgs::msg::Pose>& poses, const std::string& topic) const
{
    if (!visualizer_ || !params_.viz_enabled || topic.empty() || poses.empty()) return;
    std::vector<Eigen::Vector3d> points;
    points.reserve(poses.size());
    for (const auto& pose : poses) {
        points.emplace_back(pose.position.x, pose.position.y,
                            pose.position.z + params_.viz_z_offset);
    }
    auto& markers = visualizer_->markers(topic);
    if (points.size() >= 2) {
        markers.addLineStrip(points, 0.05, finenav::viz::Color{0.2f, 0.8f, 1.0f});
    }
    visualizer_->publish(markers, finenav::common::Frame::World);
}

}  // namespace finenav_path_decorator

FINENAV_REGISTER_PLANNER(finenav_path_decorator::PathDecoratorPlanner, path_decorator)
