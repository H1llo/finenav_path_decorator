// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>

#include "finenav_path_decorator/follow_path_builder.hpp"
#include "finenav_path_decorator/path_decorator_planner.hpp"

namespace {

using finenav_path_decorator::FollowPathBuilder;
using finenav_path_decorator::PathDecoratorPlanner;
using Pose = geometry_msgs::msg::Pose;

Pose makePose(double x, double y, double z = 0.0, double yaw = 0.0)
{
    Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;
    pose.orientation.z = std::sin(yaw * 0.5);
    pose.orientation.w = std::cos(yaw * 0.5);
    return pose;
}

template <typename PlannerT>
struct TestContext {
    finenav::core::RobotState robot;
    finenav::core::InputTrajectoryT<PlannerT> reference;
    typename PlannerT::Context context{robot, reference};
};

using DecoratorContext = TestContext<PathDecoratorPlanner>;
using FollowContext = TestContext<FollowPathBuilder>;

PathDecoratorPlanner::ConfigType decoratorConfig()
{
    PathDecoratorPlanner::ConfigType config;
    config.smooth_enabled = false;
    config.trim_distance_m = 0.0;
    return config;
}

FollowPathBuilder::ConfigType followConfig()
{
    FollowPathBuilder::ConfigType config;
    return config;
}

double arcLength(const std::vector<Pose>& poses)
{
    double length = 0.0;
    for (std::size_t i = 1; i < poses.size(); ++i) {
        const auto& a = poses[i - 1].position;
        const auto& b = poses[i].position;
        length += std::hypot(std::hypot(b.x - a.x, b.y - a.y), b.z - a.z);
    }
    return length;
}

double yawOf(const geometry_msgs::msg::Quaternion& q)
{
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

TEST(PathDecoratorPlannerTest, SeeksSmoothsKeepsEndpointsAndTrimsByArcLength)
{
    PathDecoratorPlanner planner;
    auto config = decoratorConfig();
    config.smooth_enabled = true;
    config.trim_distance_m = 0.0;
    config.smooth_max_iterations = 1000;
    planner.configure(config);

    DecoratorContext input;
    input.robot.pose = makePose(4.0, 0.0);
    for (int x = 0; x <= 10; ++x) input.reference.poses.push_back(makePose(x, 0.0));
    for (int y = 1; y <= 10; ++y) input.reference.poses.push_back(makePose(10.0, y));

    auto result = planner.plan(input.context);
    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(result->poses.size(), 17u);
    EXPECT_DOUBLE_EQ(result->poses.front().position.x, 4.0);
    EXPECT_DOUBLE_EQ(result->poses.front().position.y, 0.0);
    EXPECT_DOUBLE_EQ(result->poses.back().position.x, 10.0);
    EXPECT_DOUBLE_EQ(result->poses.back().position.y, 10.0);

    bool corner_moved_inward = false;
    for (const auto& pose : result->poses) {
        if (pose.position.x < 10.0 && pose.position.y > 0.0) corner_moved_inward = true;
    }
    EXPECT_TRUE(corner_moved_inward);

    config.trim_distance_m = 5.5;
    planner.configure(config);
    auto trimmed = planner.plan(input.context);
    ASSERT_TRUE(trimmed.has_value());
    ASSERT_FALSE(trimmed->poses.empty());
    EXPECT_DOUBLE_EQ(trimmed->poses.front().position.x, 4.0);
    EXPECT_LE(arcLength(trimmed->poses), config.trim_distance_m + 1e-12);
    EXPECT_LT(trimmed->poses.size(), result->poses.size());
}

TEST(PathDecoratorPlannerTest, SeekCanUsePlanarOrThreeDimensionalDistance)
{
    DecoratorContext input;
    input.robot.pose = makePose(0.0, 0.0, 0.0);
    input.reference.poses = {makePose(0.0, 0.0, 20.0), makePose(2.0, 0.0, 0.0),
                             makePose(3.0, 0.0, 0.0)};

    PathDecoratorPlanner planar;
    auto planar_config = decoratorConfig();
    planar_config.seek_use_2d = true;
    planar.configure(planar_config);
    const auto planar_result = planar.plan(input.context);
    ASSERT_TRUE(planar_result.has_value());
    EXPECT_DOUBLE_EQ(planar_result->poses.front().position.x, 0.0);
    EXPECT_DOUBLE_EQ(planar_result->poses.front().position.z, 20.0);

    PathDecoratorPlanner spatial;
    auto spatial_config = decoratorConfig();
    spatial_config.seek_use_2d = false;
    spatial.configure(spatial_config);
    const auto spatial_result = spatial.plan(input.context);
    ASSERT_TRUE(spatial_result.has_value());
    EXPECT_DOUBLE_EQ(spatial_result->poses.front().position.x, 2.0);
    EXPECT_DOUBLE_EQ(spatial_result->poses.front().position.z, 0.0);
}

TEST(PathDecoratorPlannerTest, DisabledProcessingAndOrientationRecomputeHandleRepeatedPoints)
{
    PathDecoratorPlanner planner;
    auto config = decoratorConfig();
    config.recompute_orientations = true;
    planner.configure(config);

    DecoratorContext input;
    input.robot.pose = makePose(0.0, 0.0);
    input.reference.poses = {makePose(0.0, 0.0, 1.5, 0.4),
                             makePose(1.0, 0.0, 1.5, 0.7),
                             makePose(1.0, 0.0, 1.5, -0.2),
                             makePose(1.0, 1.0, 1.5, 0.9)};
    auto result = planner.plan(input.context);
    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(result->poses.size(), 4u);
    EXPECT_NEAR(yawOf(result->poses[0].orientation), 0.0, 1e-12);
    EXPECT_NEAR(yawOf(result->poses[1].orientation), std::numbers::pi / 2.0, 1e-12);
    EXPECT_NEAR(yawOf(result->poses[2].orientation), std::numbers::pi / 2.0, 1e-12);
    EXPECT_NEAR(yawOf(result->poses[3].orientation), std::numbers::pi / 2.0, 1e-12);
    for (const auto& pose : result->poses) EXPECT_DOUBLE_EQ(pose.position.z, 1.5);

    DecoratorContext empty;
    auto empty_result = planner.plan(empty.context);
    ASSERT_TRUE(empty_result.has_value());
    EXPECT_TRUE(empty_result->poses.empty());

    DecoratorContext one;
    one.robot.pose = makePose(-10.0, 0.0);
    one.reference.poses = {makePose(3.0, 4.0, 2.0)};
    auto one_result = planner.plan(one.context);
    ASSERT_TRUE(one_result.has_value());
    ASSERT_EQ(one_result->poses.size(), 1u);
    EXPECT_DOUBLE_EQ(one_result->poses.front().position.x, 3.0);

    DecoratorContext two;
    two.robot.pose = makePose(0.0, 0.0);
    two.reference.poses = {makePose(0.0, 0.0), makePose(1.0, 0.0)};
    auto two_result = planner.plan(two.context);
    ASSERT_TRUE(two_result.has_value());
    EXPECT_EQ(two_result->poses.size(), 2u);
}

TEST(PathDecoratorPlannerTest, InvalidConfigurationThrowsWithoutReplacingValidConfiguration)
{
    PathDecoratorPlanner planner;
    auto valid = decoratorConfig();
    valid.trim_distance_m = 2.5;
    planner.configure(valid);

    auto invalid = valid;
    invalid.smooth_data_weight = -0.1;
    EXPECT_THROW(planner.configure(invalid), std::invalid_argument);
    invalid = valid;
    invalid.smooth_weight = -0.1;
    EXPECT_THROW(planner.configure(invalid), std::invalid_argument);
    invalid = valid;
    invalid.smooth_tolerance = 0.0;
    EXPECT_THROW(planner.configure(invalid), std::invalid_argument);
    invalid = valid;
    invalid.smooth_max_iterations = 0;
    EXPECT_THROW(planner.configure(invalid), std::invalid_argument);
    invalid = valid;
    invalid.viz_z_offset = std::numeric_limits<double>::infinity();
    EXPECT_THROW(planner.configure(invalid), std::invalid_argument);
    invalid = valid;
    invalid.trim_distance_m = -1.0;
    EXPECT_THROW(planner.configure(invalid), std::invalid_argument);

    DecoratorContext input;
    input.robot.pose = makePose(0.0, 0.0);
    input.reference.poses = {makePose(0.0, 0.0), makePose(1.0, 0.0),
                             makePose(2.0, 0.0), makePose(3.0, 0.0)};
    auto result = planner.plan(input.context);
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->poses.size(), 3u);
}

TEST(FollowPathBuilderTest, BuildsSpacedInterpolatedPathWithLinearZAndTangentYaw)
{
    FollowPathBuilder planner;
    auto config = followConfig();
    config.num_points = 10;
    config.min_point_spacing = 2.0;
    planner.configure(config);

    FollowContext input;
    input.robot.pose = makePose(0.0, 0.0, 1.0);
    input.reference.poses = {makePose(3.0, 4.0, 5.0, -1.0)};
    auto result = planner.plan(input.context);
    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(result->poses.size(), 4u);  // ceil(5 / 2) + 1
    EXPECT_DOUBLE_EQ(result->poses.front().position.x, 0.0);
    EXPECT_DOUBLE_EQ(result->poses.front().position.y, 0.0);
    EXPECT_DOUBLE_EQ(result->poses.front().position.z, 1.0);
    EXPECT_DOUBLE_EQ(result->poses.back().position.x, 3.0);
    EXPECT_DOUBLE_EQ(result->poses.back().position.y, 4.0);
    EXPECT_DOUBLE_EQ(result->poses.back().position.z, 5.0);
    for (std::size_t i = 0; i < result->poses.size(); ++i) {
        EXPECT_NEAR(result->poses[i].position.z, 1.0 + (4.0 * i / 3.0), 1e-12);
        EXPECT_NEAR(yawOf(result->poses[i].orientation), std::atan2(4.0, 3.0), 1e-12);
    }

    config.num_points = 6;
    config.min_point_spacing = 0.0;
    planner.configure(config);
    const auto zero_spacing = planner.plan(input.context);
    ASSERT_TRUE(zero_spacing.has_value());
    EXPECT_EQ(zero_spacing->poses.size(), 6u);
}

TEST(FollowPathBuilderTest, NearCoincidentEndpointsReturnTwoPosesWithGoalOrientation)
{
    FollowPathBuilder planner;
    planner.configure(followConfig());
    FollowContext input;
    input.robot.pose = makePose(1.0, 2.0, 0.5, -0.8);
    const auto goal = makePose(1.0005, 2.0, 4.0, 1.2);
    input.reference.poses = {goal};

    const auto result = planner.plan(input.context);
    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(result->poses.size(), 2u);
    EXPECT_DOUBLE_EQ(result->poses[0].position.x, 1.0);
    EXPECT_DOUBLE_EQ(result->poses[0].position.z, 0.5);
    EXPECT_DOUBLE_EQ(result->poses[1].position.x, goal.position.x);
    EXPECT_DOUBLE_EQ(result->poses[1].position.z, goal.position.z);
    EXPECT_DOUBLE_EQ(result->poses[0].orientation.z, goal.orientation.z);
    EXPECT_DOUBLE_EQ(result->poses[0].orientation.w, goal.orientation.w);
}

TEST(FollowPathBuilderTest, EmptyInputReturnsNulloptAndInvalidConfigThrows)
{
    FollowPathBuilder planner;
    auto config = followConfig();
    planner.configure(config);
    FollowContext empty;
    EXPECT_FALSE(planner.plan(empty.context).has_value());

    config.num_points = 1;
    EXPECT_THROW(planner.configure(config), std::invalid_argument);
    config = followConfig();
    config.min_point_spacing = -0.01;
    EXPECT_THROW(planner.configure(config), std::invalid_argument);
    config = followConfig();
    config.min_point_spacing = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(planner.configure(config), std::invalid_argument);
}

}  // namespace
