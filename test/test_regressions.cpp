// Copyright 2026 LRT
// Licensed under the Apache License, Version 2.0

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "test_trajectory_controller_utils.hpp"

using lifecycle_msgs::msg::State;
using test_trajectory_controllers::TrajectoryControllerTest;
using trajectory_msgs::msg::JointTrajectory;
using trajectory_msgs::msg::JointTrajectoryPoint;

namespace
{
constexpr double EPS = 1e-3;
const double NaN = std::numeric_limits<double>::quiet_NaN();
}  // namespace

class RegressionTest : public TrajectoryControllerTest
{
public:
  // controller_manager calls update() with the ROS time of its node
  static rclcpp::Time ros_time(double seconds)
  {
    return rclcpp::Time(static_cast<int64_t>(seconds * 1e9), RCL_ROS_TIME);
  }

  static JointTrajectoryPoint point(
    double time_from_start, const std::vector<double> & positions,
    const std::vector<double> & velocities = {}, const std::vector<double> & effort = {})
  {
    JointTrajectoryPoint p;
    p.time_from_start = rclcpp::Duration::from_seconds(time_from_start);
    p.positions = positions;
    p.velocities = velocities;
    p.effort = effort;
    return p;
  }

  std::shared_ptr<JointTrajectory> trajectory(
    const std::vector<JointTrajectoryPoint> & points,
    const std::vector<std::string> & joint_names = {}) const
  {
    auto msg = std::make_shared<JointTrajectory>();
    msg->header.stamp = rclcpp::Time(0, 0);
    msg->joint_names = joint_names.empty() ? joint_names_ : joint_names;
    msg->points = points;
    return msg;
  }

  void send(const std::shared_ptr<JointTrajectory> & msg) { traj_controller_->topic_callback(msg); }

  void run(double start, double end, double period = 0.01)
  {
    for (double t = start; t <= end + 1e-9; t += period)
    {
      traj_controller_->update(ros_time(t), rclcpp::Duration::from_seconds(period));
    }
  }

  rclcpp_lifecycle::State reactivate(
    const std::vector<double> & initial_pos = INITIAL_POS_JOINTS,
    const std::vector<double> & initial_vel = INITIAL_VEL_JOINTS,
    const std::vector<double> & initial_eff = INITIAL_EFF_JOINTS)
  {
    EXPECT_EQ(traj_controller_->get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
    pos_cmd_interfaces_.clear();
    vel_cmd_interfaces_.clear();
    eff_cmd_interfaces_.clear();
    pos_state_interfaces_.clear();
    vel_state_interfaces_.clear();
    return ActivateTrajectoryController(initial_pos, initial_vel, initial_eff);
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
};

//=============================================================================
// State interface flags were set from command_interfaces instead of state_interfaces
//=============================================================================
TEST_F(RegressionTest, reads_velocity_state_without_velocity_command_interface)
{
  command_interface_types_ = {"position"};
  joint_state_vel_ = {0.1, 0.2, 0.3};
  SetUpAndActivateTrajectoryController(
    executor_, {rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"})});

  run(10.0, 10.0);

  const auto state = traj_controller_->get_state_current();
  ASSERT_EQ(state.velocities.size(), 3u);
  EXPECT_NEAR(state.velocities[0], 0.1, EPS);
  EXPECT_NEAR(state.velocities[1], 0.2, EPS);
  EXPECT_NEAR(state.velocities[2], 0.3, EPS);
}

TEST_F(RegressionTest, activates_with_velocity_command_and_position_state_interface)
{
  command_interface_types_ = {"position", "velocity"};
  SetUpAndActivateTrajectoryController(
    executor_, {rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position"})});
  ASSERT_EQ(traj_controller_->get_state().id(), State::PRIMARY_STATE_ACTIVE);

  send(trajectory({point(1.0, {1.0, 2.0, 3.0})}));
  run(10.0, 11.5);

  EXPECT_NEAR(joint_pos_[0], 1.0, EPS);
  EXPECT_NEAR(joint_pos_[1], 2.0, EPS);
  EXPECT_NEAR(joint_pos_[2], 3.0, EPS);
}

//=============================================================================
// State interfaces were not cleared on deactivate, so activating again failed
//=============================================================================
TEST_F(RegressionTest, activates_again_after_deactivate)
{
  command_interface_types_ = {"position"};
  SetUpAndActivateTrajectoryController(executor_);
  ASSERT_EQ(traj_controller_->get_state().id(), State::PRIMARY_STATE_ACTIVE);

  joint_state_pos_ = {0.5, 0.6, 0.7};
  ASSERT_EQ(reactivate().id(), State::PRIMARY_STATE_ACTIVE);

  run(10.0, 10.0);
  const auto state = traj_controller_->get_state_current();
  ASSERT_EQ(state.positions.size(), 3u);
  EXPECT_NEAR(state.positions[0], 0.5, EPS);
  EXPECT_NEAR(state.positions[2], 0.7, EPS);
}

//=============================================================================
// Partial goal sent while position commands are still NaN (e.g. joint_controller references
// before the first command) produced too short position vectors
//=============================================================================
TEST_F(RegressionTest, partial_goal_with_nan_position_commands_holds_other_joints)
{
  command_interface_types_ = {"position"};
  joint_state_pos_ = {0.5, 1.5, 2.5};
  SetUpAndActivateTrajectoryController(
    executor_, {rclcpp::Parameter("allow_partial_joints_goal", true)}, false, {NaN, NaN, NaN});

  send(trajectory({point(1.0, {1.0})}, {"joint1"}));

  run(10.0, 10.5);
  EXPECT_NEAR(joint_pos_[0], 0.75, EPS);
  EXPECT_NEAR(joint_pos_[1], 1.5, EPS);
  EXPECT_NEAR(joint_pos_[2], 2.5, EPS);

  run(10.51, 11.5);
  EXPECT_NEAR(joint_pos_[0], 1.0, EPS);
  EXPECT_NEAR(joint_pos_[1], 1.5, EPS);
  EXPECT_NEAR(joint_pos_[2], 2.5, EPS);
}

//=============================================================================
// Desired state had no effort after the trajectory end (and no velocities with "none"
// interpolation) although the command interface exists
//=============================================================================
TEST_F(RegressionTest, sends_zero_effort_after_trajectory_without_effort)
{
  command_interface_types_ = {"position", "effort"};
  SetUpAndActivateTrajectoryController(executor_, {}, false, INITIAL_POS_JOINTS, INITIAL_VEL_JOINTS, {5.0, 5.0, 5.0});

  send(trajectory({point(0.5, {1.0, 2.0, 3.0}), point(1.0, {1.5, 2.5, 3.5})}));
  run(10.0, 11.5);

  EXPECT_NEAR(joint_pos_[0], 1.5, EPS);
  EXPECT_NEAR(joint_pos_[2], 3.5, EPS);
  for (size_t i = 0; i < 3; ++i)
  {
    EXPECT_EQ(joint_eff_[i], 0.0);
  }
}

TEST_F(RegressionTest, sends_zero_velocity_with_no_interpolation_and_no_velocities)
{
  command_interface_types_ = {"position", "velocity"};
  SetUpAndActivateTrajectoryController(
    executor_, {rclcpp::Parameter("interpolation_method", "none")}, false, INITIAL_POS_JOINTS,
    {5.0, 5.0, 5.0});

  send(trajectory({point(0.5, {1.0, 2.0, 3.0}), point(1.0, {1.5, 2.5, 3.5})}));

  run(10.0, 10.7);
  EXPECT_NEAR(joint_pos_[0], 1.5, EPS);
  for (size_t i = 0; i < 3; ++i)
  {
    EXPECT_EQ(joint_vel_[i], 0.0);
  }
}

//=============================================================================
// query_state service sampled the trajectory executed in update(), so asking about a future
// time made the controller jump to the end of the trajectory
//=============================================================================
TEST_F(RegressionTest, query_state_does_not_change_executed_trajectory)
{
  command_interface_types_ = {"position"};
  SetUpAndActivateTrajectoryController(executor_);

  send(trajectory(
    {point(1.0, {1.0, 1.0, 1.0}), point(2.0, {2.0, 2.0, 2.0}), point(3.0, {3.0, 3.0, 3.0})}));
  run(10.0, 11.5);
  EXPECT_NEAR(joint_pos_[0], 1.5, EPS);

  auto request = std::make_shared<control_msgs::srv::QueryTrajectoryState::Request>();
  auto response = std::make_shared<control_msgs::srv::QueryTrajectoryState::Response>();
  request->time = ros_time(12.5);
  traj_controller_->query_state_service(request, response);
  EXPECT_TRUE(response->success);
  ASSERT_EQ(response->position.size(), 3u);
  EXPECT_NEAR(response->position[0], 2.5, EPS);

  run(11.51, 11.51);
  EXPECT_NEAR(joint_pos_[0], 1.51, EPS);
}

//=============================================================================
// Hold position message kept velocities and effort of the last successful goal point
//=============================================================================
TEST_F(RegressionTest, hold_position_has_no_velocity_and_effort_after_success)
{
  command_interface_types_ = {"position", "velocity", "effort"};
  SetUpAndActivateTrajectoryController(executor_);

  send(trajectory(
    {point(0.5, {1.0, 2.0, 3.0}),
     point(1.0, {1.5, 2.5, 3.5}, {0.5, 0.5, 0.5}, {2.0, 2.0, 2.0})}));
  run(10.0, 11.5);

  traj_controller_->set_success_trajectory_point();
  const auto hold_point = traj_controller_->set_hold_position()->points.at(0);

  ASSERT_EQ(hold_point.positions.size(), 3u);
  ASSERT_EQ(hold_point.velocities.size(), 3u);
  ASSERT_EQ(hold_point.effort.size(), 3u);
  for (size_t i = 0; i < 3; ++i)
  {
    EXPECT_NEAR(hold_point.positions[i], 1.5 + static_cast<double>(i), EPS);
    EXPECT_EQ(hold_point.velocities[i], 0.0);
    EXPECT_EQ(hold_point.effort[i], 0.0);
  }
}

//=============================================================================
// Effort command interface is NaN before the first command, it was used as the initial state
//=============================================================================
TEST_F(RegressionTest, interpolates_effort_from_zero_when_effort_command_is_nan)
{
  command_interface_types_ = {"position", "effort"};
  SetUpAndActivateTrajectoryController(
    executor_, {}, false, INITIAL_POS_JOINTS, INITIAL_VEL_JOINTS, {NaN, NaN, NaN});

  send(trajectory({point(1.0, {1.0, 2.0, 3.0}, {}, {2.0, 2.0, 2.0})}));
  run(10.0, 10.5);

  for (size_t i = 0; i < 3; ++i)
  {
    EXPECT_NEAR(joint_eff_[i], 1.0, EPS);
  }
}

//=============================================================================
// With allow_integration_in_goal_trajectories, points without positions and velocities (effort
// only) were accepted, although positions cannot be deduced from them (out of bounds access)
//=============================================================================
TEST_F(RegressionTest, rejects_trajectories_that_cannot_be_integrated)
{
  command_interface_types_ = {"position", "effort"};
  SetUpAndActivateTrajectoryController(
    executor_, {rclcpp::Parameter("allow_integration_in_goal_trajectories", true)});

  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(
    *trajectory({point(1.0, {}, {}, {1.0, 1.0, 1.0})})));
  EXPECT_TRUE(traj_controller_->validate_trajectory_msg(
    *trajectory({point(1.0, {}, {0.1, 0.1, 0.1})})));
}

TEST_F(RegressionTest, rejects_trajectories_without_positions_with_no_interpolation)
{
  command_interface_types_ = {"position"};
  SetUpAndActivateTrajectoryController(
    executor_, {rclcpp::Parameter("allow_integration_in_goal_trajectories", true),
                rclcpp::Parameter("interpolation_method", "none")});

  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(
    *trajectory({point(1.0, {}, {0.1, 0.1, 0.1})})));
}

//=============================================================================
// Empty state_interfaces were accepted, but the position state is needed to start the
// interpolation of a new trajectory
//=============================================================================
TEST_F(RegressionTest, requires_position_state_interface)
{
  command_interface_types_ = {"position"};
  EXPECT_EQ(
    SetUpTrajectoryControllerLocal(
      {rclcpp::Parameter("state_interfaces", std::vector<std::string>{})}),
    controller_interface::return_type::ERROR);
}

//=============================================================================
// With interpolate_from_desired_state the first trajectory after activating again was
// interpolated from the time of the last command before deactivation, so it jumped
//=============================================================================
TEST_F(RegressionTest, interpolates_from_activation_time_after_activating_again)
{
  command_interface_types_ = {"position"};
  SetUpAndActivateTrajectoryController(
    executor_, {rclcpp::Parameter("interpolate_from_desired_state", true)});

  send(trajectory({point(1.0, {1.0, 1.0, 1.0})}));
  run(10.0, 11.5);
  EXPECT_NEAR(joint_pos_[0], 1.0, EPS);

  joint_state_pos_ = {1.0, 1.0, 1.0};
  ASSERT_EQ(reactivate().id(), State::PRIMARY_STATE_ACTIVE);

  send(trajectory({point(1.0, {2.0, 2.0, 2.0})}));
  run(100.0, 100.5);
  EXPECT_NEAR(joint_pos_[0], 1.5, EPS);
}

//=============================================================================
// Effort was set to zero instead of the segment boundary value when the sample time was
// outside of the segment (e.g. query_state for a time before the trajectory)
//=============================================================================
TEST(TrajectoryRegressionTest, keeps_boundary_effort_when_sample_time_is_outside_segment)
{
  joint_forward_trajectory_controller::Trajectory trajectory;
  JointTrajectoryPoint state_a, state_b, output;
  state_a.positions = {0.0};
  state_a.effort = {1.0};
  state_b.positions = {1.0};
  state_b.effort = {3.0};
  const auto time_a = RegressionTest::ros_time(10.0);
  const auto time_b = RegressionTest::ros_time(11.0);

  trajectory.interpolate_between_points(
    time_a, state_a, time_b, state_b, RegressionTest::ros_time(12.0), output);
  EXPECT_NEAR(output.positions[0], 1.0, EPS);
  EXPECT_NEAR(output.effort[0], 3.0, EPS);

  trajectory.interpolate_between_points(
    time_a, state_a, time_b, state_b, RegressionTest::ros_time(9.0), output);
  EXPECT_NEAR(output.positions[0], 0.0, EPS);
  EXPECT_NEAR(output.effort[0], 1.0, EPS);
}

//=============================================================================
// Empty joints passed configuration and then command_interface_configuration() called
// std::exit(), killing the whole controller_manager
//=============================================================================
TEST_F(RegressionTest, configure_fails_with_empty_joints)
{
  command_interface_types_ = {"position"};
  joint_names_.clear();
  ASSERT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::OK);
  EXPECT_EQ(
    traj_controller_->get_node()->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}
