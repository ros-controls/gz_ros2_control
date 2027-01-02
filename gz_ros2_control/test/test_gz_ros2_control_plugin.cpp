// Copyright 2026 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointType.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <sdf/Element.hh>
#include <sdf/Joint.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>

#include <rclcpp/duration.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/parameter_value.hpp>
#include <rclcpp/utilities.hpp>

#include "gz_ros2_control_plugin_utils.hpp"

namespace
{
using gz_ros2_control::detail::BuildRosArguments;
using gz_ros2_control::detail::CheckPeriodMismatch;
using gz_ros2_control::detail::ComputeEffectivePeriod;
using gz_ros2_control::detail::CreatePluginNode;
using gz_ros2_control::detail::GetEnabledJoints;
using gz_ros2_control::detail::NormalizeNamespace;
using gz_ros2_control::detail::ParsePluginConfig;
using gz_ros2_control::detail::PeriodMismatch;
using gz_ros2_control::detail::PluginConfig;
using gz_ros2_control::detail::ShouldUpdate;

// Parse a <plugin> element with the given contents the same way Gazebo does
class PluginSdf
{
public:
  explicit PluginSdf(const std::string & plugin_contents)
  {
    const std::string sdf_string =
      "<?xml version='1.0'?>"
      "<sdf version='1.10'>"
      "  <model name='robot'>"
      "    <link name='base'/>"
      "    <plugin filename='gz_ros2_control-system'"
      "            name='gz_ros2_control::GazeboSimROS2ControlPlugin'>" +
      plugin_contents +
      "    </plugin>"
      "  </model>"
      "</sdf>";
    const auto errors = root_.LoadSdfString(sdf_string);
    EXPECT_TRUE(errors.empty());
  }

  sdf::ElementConstPtr Element() const
  {
    return root_.Model()->Element()->FindElement("plugin");
  }

private:
  sdf::Root root_;
};

std::optional<PluginConfig> Parse(const std::string & plugin_contents, std::string & error)
{
  const PluginSdf sdf(plugin_contents);
  return ParsePluginConfig(sdf.Element(), error);
}

std::optional<PluginConfig> Parse(const std::string & plugin_contents)
{
  std::string error;
  return Parse(plugin_contents, error);
}

// Shuts the rcl context down and removes a temporary parameters file when it
// goes out of scope, including on an early ASSERT return.
class ScopedRclContext
{
public:
  ScopedRclContext(const std::string & param_file, const std::string & global_param_file)
  : param_file_(param_file), global_param_file_(global_param_file)
  {
  }

  ScopedRclContext(const ScopedRclContext &) = delete;
  ScopedRclContext & operator=(const ScopedRclContext &) = delete;

  ~ScopedRclContext()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    if (!param_file_.empty()) {
      std::remove(param_file_.c_str());
    }
    if (!global_param_file_.empty()) {
      std::remove(global_param_file_.c_str());
    }
  }

private:
  std::string param_file_;
  std::string global_param_file_;
};

class GetEnabledJointsTest : public ::testing::Test
{
protected:
  gz::sim::Entity CreateModel(const std::string & name)
  {
    const auto model = ecm_.CreateEntity();
    ecm_.CreateComponent(model, gz::sim::components::Model());
    ecm_.CreateComponent(model, gz::sim::components::Name(name));
    return model;
  }

  gz::sim::Entity CreateJoint(
    const gz::sim::Entity & model, const std::string & name, sdf::JointType type)
  {
    const auto joint = ecm_.CreateEntity();
    ecm_.CreateComponent(joint, gz::sim::components::Joint());
    ecm_.CreateComponent(joint, gz::sim::components::Name(name));
    ecm_.CreateComponent(joint, gz::sim::components::JointType(type));
    ecm_.CreateComponent(joint, gz::sim::components::ParentEntity(model));
    return joint;
  }

  gz::sim::EntityComponentManager ecm_;
  rclcpp::Logger logger_{rclcpp::get_logger("test_gz_ros2_control_plugin")};
};
}  // namespace

TEST(ParsePluginConfig, DefaultsWithOnlyParameters)
{
  const auto config = Parse("<parameters>controllers.yaml</parameters>");
  ASSERT_TRUE(config.has_value());
  EXPECT_EQ(config->parameter_files, std::vector<std::string>{"controllers.yaml"});
  EXPECT_EQ(config->controller_manager_name, "controller_manager");
  EXPECT_DOUBLE_EQ(config->hardware_init_timeout, 0.0);
  EXPECT_TRUE(config->hold_joints);
  EXPECT_DOUBLE_EQ(config->position_proportional_gain, 0.1);
  EXPECT_EQ(config->ns, "/");
  EXPECT_TRUE(config->remappings.empty());
}

TEST(ParsePluginConfig, AllTagsOverridden)
{
  const auto config = Parse(
    "<parameters>controllers.yaml</parameters>"
    "<controller_manager_name>my_cm</controller_manager_name>"
    "<hardware_init_timeout>30.5</hardware_init_timeout>"
    "<hold_joints>false</hold_joints>"
    "<position_proportional_gain>2.5</position_proportional_gain>"
    "<ros>"
    "  <namespace>/robot</namespace>"
    "  <remapping>/cmd:=/robot/cmd</remapping>"
    "</ros>");
  ASSERT_TRUE(config.has_value());
  EXPECT_EQ(config->controller_manager_name, "my_cm");
  EXPECT_DOUBLE_EQ(config->hardware_init_timeout, 30.5);
  EXPECT_FALSE(config->hold_joints);
  EXPECT_DOUBLE_EQ(config->position_proportional_gain, 2.5);
  EXPECT_EQ(config->ns, "/robot");
  EXPECT_EQ(config->remappings, std::vector<std::string>{"/cmd:=/robot/cmd"});
}

TEST(ParsePluginConfig, MultipleParametersKeptInOrder)
{
  const auto config = Parse(
    "<parameters>first.yaml</parameters>"
    "<parameters>second.yaml</parameters>"
    "<parameters>third.yaml</parameters>");
  ASSERT_TRUE(config.has_value());
  EXPECT_EQ(
    config->parameter_files,
    (std::vector<std::string>{"first.yaml", "second.yaml", "third.yaml"}));
}

TEST(ParsePluginConfig, MissingParametersFails)
{
  std::string error;
  EXPECT_FALSE(Parse("<hold_joints>false</hold_joints>", error).has_value());
  EXPECT_FALSE(error.empty());
}

TEST(ParsePluginConfig, EmptyParametersFails)
{
  std::string error;
  EXPECT_FALSE(Parse("<parameters></parameters>", error).has_value());
  EXPECT_FALSE(error.empty());
}

TEST(ParsePluginConfig, LaterEmptyParametersFails)
{
  std::string error;
  EXPECT_FALSE(
    Parse(
      "<parameters>controllers.yaml</parameters>"
      "<parameters></parameters>", error).has_value());
  EXPECT_FALSE(error.empty());
}

TEST(ParsePluginConfig, MultipleRemappingsKeptInOrder)
{
  const auto config = Parse(
    "<parameters>controllers.yaml</parameters>"
    "<ros>"
    "  <remapping>a:=b</remapping>"
    "  <remapping>c:=d</remapping>"
    "</ros>");
  ASSERT_TRUE(config.has_value());
  EXPECT_EQ(config->remappings, (std::vector<std::string>{"a:=b", "c:=d"}));
}

TEST(ParsePluginConfig, RosWithoutNamespaceKeepsRoot)
{
  const auto config = Parse(
    "<parameters>controllers.yaml</parameters>"
    "<ros><remapping>a:=b</remapping></ros>");
  ASSERT_TRUE(config.has_value());
  EXPECT_EQ(config->ns, "/");
}

TEST(ParsePluginConfig, RelativeNamespaceMadeAbsolute)
{
  const auto config = Parse(
    "<parameters>controllers.yaml</parameters>"
    "<ros><namespace>robot</namespace></ros>");
  ASSERT_TRUE(config.has_value());
  EXPECT_EQ(config->ns, "/robot");
}

TEST(NormalizeNamespace, AddsLeadingSlash)
{
  EXPECT_EQ(NormalizeNamespace(""), "/");
  EXPECT_EQ(NormalizeNamespace("ns"), "/ns");
  EXPECT_EQ(NormalizeNamespace("/ns"), "/ns");
  EXPECT_EQ(NormalizeNamespace("a/b"), "/a/b");
}

TEST(NormalizeNamespace, RemovesTrailingSlash)
{
  EXPECT_EQ(NormalizeNamespace("/"), "/");
  EXPECT_EQ(NormalizeNamespace("//"), "/");
  EXPECT_EQ(NormalizeNamespace("ns/"), "/ns");
  EXPECT_EQ(NormalizeNamespace("/a/b//"), "/a/b");
}

TEST(BuildRosArguments, ParameterFilesOnly)
{
  PluginConfig config;
  config.parameter_files = {"a.yaml", "b.yaml"};
  EXPECT_EQ(
    BuildRosArguments(config),
    (std::vector<std::string>{
    "--ros-args", "--params-file", "a.yaml", "--params-file", "b.yaml"}));
}

TEST(BuildRosArguments, ParameterFilesAndRemappings)
{
  PluginConfig config;
  config.parameter_files = {"a.yaml"};
  config.remappings = {"x:=y", "z:=w"};
  EXPECT_EQ(
    BuildRosArguments(config),
    (std::vector<std::string>{
    "--ros-args", "--params-file", "a.yaml", "--remap", "x:=y", "--remap", "z:=w"}));
}

TEST(BuildRosArguments, NoParameterFiles)
{
  EXPECT_EQ(BuildRosArguments(PluginConfig{}), std::vector<std::string>{"--ros-args"});
}

TEST_F(GetEnabledJointsTest, SingleAxisJointsKept)
{
  const auto model = CreateModel("robot");
  const auto revolute = CreateJoint(model, "revolute", sdf::JointType::REVOLUTE);
  const auto prismatic = CreateJoint(model, "prismatic", sdf::JointType::PRISMATIC);
  const auto continuous = CreateJoint(model, "continuous", sdf::JointType::CONTINUOUS);
  const auto gearbox = CreateJoint(model, "gearbox", sdf::JointType::GEARBOX);

  const std::map<std::string, gz::sim::Entity> expected = {
    {"revolute", revolute},
    {"prismatic", prismatic},
    {"continuous", continuous},
    {"gearbox", gearbox}};
  EXPECT_EQ(GetEnabledJoints(model, ecm_, logger_), expected);
}

TEST_F(GetEnabledJointsTest, FixedJointsSkipped)
{
  const auto model = CreateModel("robot");
  const auto revolute = CreateJoint(model, "revolute", sdf::JointType::REVOLUTE);
  CreateJoint(model, "fixed", sdf::JointType::FIXED);

  const std::map<std::string, gz::sim::Entity> expected = {{"revolute", revolute}};
  EXPECT_EQ(GetEnabledJoints(model, ecm_, logger_), expected);
}

TEST_F(GetEnabledJointsTest, MultiAxisJointsSkipped)
{
  const auto model = CreateModel("robot");
  CreateJoint(model, "ball", sdf::JointType::BALL);
  CreateJoint(model, "screw", sdf::JointType::SCREW);
  CreateJoint(model, "universal", sdf::JointType::UNIVERSAL);
  CreateJoint(model, "revolute2", sdf::JointType::REVOLUTE2);

  EXPECT_TRUE(GetEnabledJoints(model, ecm_, logger_).empty());
}

TEST_F(GetEnabledJointsTest, OtherModelsIgnored)
{
  const auto robot = CreateModel("robot");
  const auto other = CreateModel("other");
  const auto joint = CreateJoint(robot, "joint", sdf::JointType::REVOLUTE);
  CreateJoint(other, "other_joint", sdf::JointType::REVOLUTE);

  const std::map<std::string, gz::sim::Entity> expected = {{"joint", joint}};
  EXPECT_EQ(GetEnabledJoints(robot, ecm_, logger_), expected);
}

TEST_F(GetEnabledJointsTest, JointWithoutNameSkipped)
{
  const auto model = CreateModel("robot");
  const auto revolute = CreateJoint(model, "revolute", sdf::JointType::REVOLUTE);
  const auto unnamed = CreateJoint(model, "unnamed", sdf::JointType::REVOLUTE);
  ecm_.RemoveComponent<gz::sim::components::Name>(unnamed);

  const std::map<std::string, gz::sim::Entity> expected = {{"revolute", revolute}};
  EXPECT_EQ(GetEnabledJoints(model, ecm_, logger_), expected);
}

TEST_F(GetEnabledJointsTest, JointWithoutTypeSkipped)
{
  const auto model = CreateModel("robot");
  const auto revolute = CreateJoint(model, "revolute", sdf::JointType::REVOLUTE);
  const auto untyped = CreateJoint(model, "untyped", sdf::JointType::REVOLUTE);
  ecm_.RemoveComponent<gz::sim::components::JointType>(untyped);

  const std::map<std::string, gz::sim::Entity> expected = {{"revolute", revolute}};
  EXPECT_EQ(GetEnabledJoints(model, ecm_, logger_), expected);
}

TEST_F(GetEnabledJointsTest, ModelWithoutJoints)
{
  const auto model = CreateModel("robot");
  EXPECT_TRUE(GetEnabledJoints(model, ecm_, logger_).empty());
}

TEST(CheckPeriodMismatch, ComparesPeriods)
{
  const rclcpp::Duration one_ms(0, 1000000);
  const rclcpp::Duration ten_ms(0, 10000000);
  EXPECT_EQ(CheckPeriodMismatch(one_ms, one_ms), PeriodMismatch::kNone);
  EXPECT_EQ(CheckPeriodMismatch(one_ms, ten_ms), PeriodMismatch::kControlFaster);
  EXPECT_EQ(CheckPeriodMismatch(ten_ms, one_ms), PeriodMismatch::kControlSlower);
}

TEST(NodeParameterLoading, ParametersFileOverridesReachNode)
{
  // Regression test for #962: Configure creates the plugin node through
  // CreatePluginNode, which carries the plugin's ROS arguments on the node.
  // When the rcl context was already initialized without the <parameters>
  // file (e.g. by another plugin in the same process), a node created from
  // the context's arguments alone never sees that file, and the declared
  // defaults silently win.
  const std::string param_file =
    (std::filesystem::temp_directory_path() /
    "test_gz_ros2_control_plugin_parameters.yaml").string();
  // Parameters file of the plugin that initialized the context first: its
  // hold_joints value must not leak into this plugin's node
  const std::string global_param_file =
    (std::filesystem::temp_directory_path() /
    "test_gz_ros2_control_plugin_global_parameters.yaml").string();
  ScopedRclContext scoped_context(param_file, global_param_file);
  {
    std::ofstream out(param_file);
    ASSERT_TRUE(out.is_open());
    out << "/**:\n"
      "  ros__parameters:\n"
      "    position_proportional_gain: 0.5\n";
  }
  {
    std::ofstream out(global_param_file);
    ASSERT_TRUE(out.is_open());
    out << "/**:\n"
      "  ros__parameters:\n"
      "    hold_joints: false\n";
  }

  // The SDF gain (2.5) differs from both the compiled-in default (0.1) and
  // the value in the parameters file (0.5)
  const auto config = Parse(
    "<parameters>" + param_file + "</parameters>"
    "<position_proportional_gain>2.5</position_proportional_gain>");
  ASSERT_TRUE(config.has_value());
  const auto arguments = BuildRosArguments(*config);

  // Simulate the context already being initialized with another plugin's
  // arguments, as happens when that plugin initializes it first
  const std::string context_argv_storage[] = {
    "test_gz_ros2_control_plugin", "--ros-args", "--params-file", global_param_file};
  const char * context_argv[] = {
    context_argv_storage[0].c_str(), context_argv_storage[1].c_str(),
    context_argv_storage[2].c_str(), context_argv_storage[3].c_str()};
  rclcpp::init(4, context_argv);

  double loaded_gain = 0.0;
  bool loaded_hold_joints = false;
  {
    // The node creation used by Configure itself
    auto node = CreatePluginNode(
      "gz_ros_control", config->ns, arguments,
      rclcpp::get_logger("test_gz_ros2_control_plugin"));
    ASSERT_TRUE(node != nullptr);
    node->declare_parameter(
      "position_proportional_gain",
      rclcpp::ParameterValue(config->position_proportional_gain));
    loaded_gain = node->get_parameter("position_proportional_gain").as_double();
    node->declare_parameter("hold_joints", rclcpp::ParameterValue(true));
    loaded_hold_joints = node->get_parameter("hold_joints").as_bool();
  }

  // scoped_context shuts the context down and removes the parameters file,
  // even if an ASSERT above returned early
  // The parameters file wins over the SDF value because the arguments are
  // carried on the node; without them the SDF value would silently win
  EXPECT_DOUBLE_EQ(loaded_gain, 0.5);
  // The first plugin's hold_joints=false stays in the context's global
  // arguments and does not leak into this node, so the declared default wins
  EXPECT_TRUE(loaded_hold_joints);
}

TEST(ShouldUpdate, ComparesElapsedTimeWithControlPeriod)
{
  const rclcpp::Duration control_period(0, 10000000);
  EXPECT_FALSE(ShouldUpdate(rclcpp::Duration(0, 0), control_period));
  EXPECT_FALSE(ShouldUpdate(rclcpp::Duration(0, 9999999), control_period));
  EXPECT_TRUE(ShouldUpdate(rclcpp::Duration(0, 10000000), control_period));
  EXPECT_TRUE(ShouldUpdate(rclcpp::Duration(0, 25000000), control_period));
}

TEST(ShouldUpdate, RunsAtControlRateWithFasterSimulation)
{
  // Same bookkeeping as PostUpdate: 1 ms simulation steps, 100 Hz controllers
  const rclcpp::Duration gazebo_period(0, 1000000);
  const rclcpp::Duration control_period(0, 10000000);
  rclcpp::Duration sim_time(0, 0);
  rclcpp::Duration last_update(0, 0);
  std::vector<int64_t> update_times_ms;
  for (int step = 0; step < 50; ++step) {
    sim_time = sim_time + gazebo_period;
    if (ShouldUpdate(sim_time - last_update, control_period)) {
      last_update = sim_time;
      update_times_ms.push_back(sim_time.nanoseconds() / 1000000);
    }
  }
  EXPECT_EQ(update_times_ms, (std::vector<int64_t>{10, 20, 30, 40, 50}));
}

TEST(ShouldUpdate, RunsEveryStepWithSlowerSimulation)
{
  // 20 ms simulation steps are slower than the 10 ms control period
  const rclcpp::Duration gazebo_period(0, 20000000);
  const rclcpp::Duration control_period(0, 10000000);
  rclcpp::Duration sim_time(0, 0);
  rclcpp::Duration last_update(0, 0);
  int updates = 0;
  for (int step = 0; step < 5; ++step) {
    sim_time = sim_time + gazebo_period;
    if (ShouldUpdate(sim_time - last_update, control_period)) {
      last_update = sim_time;
      ++updates;
    }
  }
  EXPECT_EQ(updates, 5);
}

TEST(ComputeEffectivePeriod, EqualAndExactMultiplePeriods)
{
  const rclcpp::Duration one_ms(0, 1000000);
  const rclcpp::Duration ten_ms(0, 10000000);

  const auto equal = ComputeEffectivePeriod(one_ms, one_ms);
  EXPECT_FALSE(equal.not_multiple);
  EXPECT_EQ(equal.steps_per_update, 1);
  EXPECT_EQ(equal.effective_period, one_ms);
  EXPECT_DOUBLE_EQ(equal.effective_rate_hz, 1000.0);

  const auto exact_multiple = ComputeEffectivePeriod(ten_ms, one_ms);
  EXPECT_FALSE(exact_multiple.not_multiple);
  EXPECT_EQ(exact_multiple.steps_per_update, 10);
  EXPECT_EQ(exact_multiple.effective_period, ten_ms);
  EXPECT_DOUBLE_EQ(exact_multiple.effective_rate_hz, 100.0);
}

TEST(ComputeEffectivePeriod, NonMultipleControlPeriodLowersEffectiveRate)
{
  // 750 Hz control period (1,333,333 ns) on a 1 ms physics step updates every 2 ms (500 Hz)
  const rclcpp::Duration control_750hz(0, 1333333);
  const rclcpp::Duration one_ms(0, 1000000);
  const auto info_750 = ComputeEffectivePeriod(control_750hz, one_ms);
  EXPECT_TRUE(info_750.not_multiple);
  EXPECT_EQ(info_750.steps_per_update, 2);
  EXPECT_EQ(info_750.effective_period, rclcpp::Duration(0, 2000000));
  EXPECT_DOUBLE_EQ(info_750.effective_rate_hz, 500.0);

  // 300 Hz control period (3,333,333 ns) on a 1 ms physics step updates every 4 ms (250 Hz)
  const rclcpp::Duration control_300hz(0, 3333333);
  const auto info_300 = ComputeEffectivePeriod(control_300hz, one_ms);
  EXPECT_TRUE(info_300.not_multiple);
  EXPECT_EQ(info_300.steps_per_update, 4);
  EXPECT_EQ(info_300.effective_period, rclcpp::Duration(0, 4000000));
  EXPECT_DOUBLE_EQ(info_300.effective_rate_hz, 250.0);
}

TEST(ComputeEffectivePeriod, HandlesNanosecondRoundingAndTruncation)
{
  // 750 Hz (1,333,333 ns) with 1/1500 s rounded up (666,667 ns) stays at 2 steps (~750 Hz)
  const rclcpp::Duration control_750hz(0, 1333333);
  const rclcpp::Duration step_rounded_up(0, 666667);
  const auto rounded = ComputeEffectivePeriod(control_750hz, step_rounded_up);
  EXPECT_FALSE(rounded.not_multiple);
  EXPECT_EQ(rounded.steps_per_update, 2);
  EXPECT_NEAR(rounded.effective_rate_hz, 750.0, 1e-2);

  // Truncating 1/1500 s to 666,666 ns leaves 2 steps 1 ns short, dropping to 3 steps (~500 Hz)
  const rclcpp::Duration step_truncated(0, 666666);
  const auto truncated = ComputeEffectivePeriod(control_750hz, step_truncated);
  EXPECT_TRUE(truncated.not_multiple);
  EXPECT_EQ(truncated.steps_per_update, 3);
  EXPECT_NEAR(truncated.effective_rate_hz, 500.0, 1e-2);
}

TEST(ComputeEffectivePeriod, ControlFasterAndNonPositiveGuards)
{
  const rclcpp::Duration one_ms(0, 1000000);
  const rclcpp::Duration ten_ms(0, 10000000);
  const auto faster = ComputeEffectivePeriod(one_ms, ten_ms);
  EXPECT_FALSE(faster.not_multiple);
  EXPECT_EQ(faster.steps_per_update, 1);
  EXPECT_EQ(faster.effective_period, ten_ms);
  EXPECT_DOUBLE_EQ(faster.effective_rate_hz, 100.0);

  const rclcpp::Duration zero(0, 0);
  const auto zero_step = ComputeEffectivePeriod(one_ms, zero);
  EXPECT_FALSE(zero_step.not_multiple);
  EXPECT_EQ(zero_step.steps_per_update, 0);
  EXPECT_DOUBLE_EQ(zero_step.effective_rate_hz, 0.0);

  const auto zero_control = ComputeEffectivePeriod(zero, one_ms);
  EXPECT_FALSE(zero_control.not_multiple);
  EXPECT_EQ(zero_control.steps_per_update, 0);
  EXPECT_DOUBLE_EQ(zero_control.effective_rate_hz, 0.0);
}

TEST(ShouldUpdate, NonMultiplePeriodMatchesEffectiveStepCount)
{
  // 750 Hz controller on 1 ms step fires every 2 ms (500 Hz) in PostUpdate
  const rclcpp::Duration gazebo_period(0, 1000000);
  const rclcpp::Duration control_period(0, 1333333);
  const auto effective = ComputeEffectivePeriod(control_period, gazebo_period);
  ASSERT_EQ(effective.steps_per_update, 2);

  rclcpp::Duration sim_time(0, 0);
  rclcpp::Duration last_update(0, 0);
  std::vector<int64_t> update_times_ms;
  for (int step = 0; step < 10; ++step) {
    sim_time = sim_time + gazebo_period;
    if (ShouldUpdate(sim_time - last_update, control_period)) {
      last_update = sim_time;
      update_times_ms.push_back(sim_time.nanoseconds() / 1000000);
    }
  }
  EXPECT_EQ(update_times_ms, (std::vector<int64_t>{2, 4, 6, 8, 10}));
}
