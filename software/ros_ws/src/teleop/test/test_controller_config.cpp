/**
 * @file test_controller_config.cpp
 * @brief Tests reading and checking the config, without starting a node.
 */

#include <gtest/gtest.h>

#include <stdexcept>

#include "generic_controller/controller_config.hpp"

using controller_config::comparison_direction;
using controller_config::comparison_equality;
using controller_config::load;
using controller_config::parameters_t;
using rclcpp::ParameterValue;

static parameters_t make_parameters()
{
    return {
        {"device.name", ParameterValue("Test pad")},
        {"device.enables.deadman.axis", ParameterValue(2)},
        {"device.enables.deadman.rest", ParameterValue(1.0)},
        {"device.enables.deadman.pressed", ParameterValue(-1.0)},
        {"device.enables.turbo.button", ParameterValue(5)},
        {"device.enables.turbo.priority", ParameterValue(1)},
        {"device.inputs.forward.axis", ParameterValue(1)},
        {"device.inputs.forward.deadband", ParameterValue(0.1)},
        {"device.inputs.forward.scaling.default", ParameterValue(0.5)},
        {"device.inputs.forward.scaling.turbo", ParameterValue(2.0)},
        {"task.drive.interface_type", ParameterValue("geometry_msgs/msg/TwistStamped")},
        {"task.drive.topic", ParameterValue("joy_vel")},
        {"task.drive.deadman", ParameterValue("deadman")},
        {"task.drive.message.twist.linear.x", ParameterValue("forward")},
    };
}

static void add_service_task(parameters_t& parameters)
{
    parameters["task.lights.interface_type"] = ParameterValue("std_srvs/srv/SetBool");
    parameters["task.lights.service"] = ParameterValue("/lights/set");
    parameters["task.lights.trigger"] = ParameterValue("turbo");
}

static void expect_rejected(const parameters_t& parameters, const std::string& reason)
{
    try
    {
        load(parameters);
        ADD_FAILURE() << "accepted, expected: " << reason;
    }
    catch (const std::runtime_error& error)
    {
        EXPECT_NE(std::string(error.what()).find(reason), std::string::npos)
            << "expected: " << reason << "\nactual: " << error.what();
    }
}

static void expect_override_rejected(const std::string& name, const ParameterValue& value,
                                     const std::string& reason)
{
    SCOPED_TRACE(name);
    parameters_t parameters = make_parameters();
    parameters[name] = value;
    expect_rejected(parameters, reason);
}

TEST(ControllerConfig, ReadsPad)
{
    const auto pad = load(make_parameters()).pad;
    EXPECT_EQ(pad.name, "Test pad");
    EXPECT_EQ(pad.enables.size(), 2u);
    EXPECT_EQ(pad.enables.at("deadman").source.axis, 2);
    EXPECT_EQ(pad.enables.at("deadman").source.pressed, -1.0);
    EXPECT_EQ(pad.enables.at("turbo").source.button, 5);
    EXPECT_EQ(pad.enables.at("turbo").priority, 1);

    const auto& forward = pad.inputs.at("forward");
    EXPECT_EQ(forward.source.axis, 1);
    EXPECT_DOUBLE_EQ(forward.source.deadband, 0.1);
    EXPECT_DOUBLE_EQ(forward.default_scale, 0.5);
    EXPECT_DOUBLE_EQ(forward.enable_scales.at("turbo"), 2.0);
}

TEST(ControllerConfig, ReadsTopicTaskWithDefaults)
{
    const auto config = load(make_parameters());
    EXPECT_TRUE(config.service_tasks.empty());
    const auto& task = config.topic_tasks.at("drive");
    EXPECT_EQ(task.topic, "joy_vel");
    EXPECT_DOUBLE_EQ(task.frequency, 20.0);
    EXPECT_EQ(task.timeout_ns, 500000000);
    EXPECT_EQ(task.stop_burst, 5);
    EXPECT_EQ(task.publish_deadmans, std::set<std::string>{"deadman"});

    ASSERT_EQ(task.fields.size(), 1u);
    EXPECT_EQ(task.fields[0].path, "twist.linear.x");
    EXPECT_EQ(task.fields[0].name, "forward");
    EXPECT_EQ(task.fields[0].deadman, "deadman");
    EXPECT_FALSE(task.fields[0].is_enable);
    EXPECT_FALSE(task.fields[0].index.has_value());
}

TEST(ControllerConfig, ReadsServiceTask)
{
    parameters_t parameters = make_parameters();
    add_service_task(parameters);
    parameters["task.lights.message.data"] = ParameterValue("turbo");

    const auto config = load(parameters);
    const auto& task = config.service_tasks.at("lights");
    EXPECT_EQ(task.service, "/lights/set");
    EXPECT_EQ(task.trigger, "turbo");
    EXPECT_FALSE(task.deadman.has_value());
    ASSERT_EQ(task.fields.size(), 1u);
    EXPECT_TRUE(task.fields[0].is_enable);
}

TEST(ControllerConfig, ListsBecomeIndexedFields)
{
    parameters_t parameters = make_parameters();
    parameters["task.drive.message.velocity"] =
        ParameterValue(std::vector<std::string>{"forward", "forward"});

    const auto config = load(parameters);
    const auto& fields = config.topic_tasks.at("drive").fields;
    ASSERT_EQ(fields.size(), 3u);
    EXPECT_EQ(fields[1].index, 0u);
    EXPECT_EQ(fields[2].index, 1u);
}

TEST(ControllerConfig, InputDeadmanReplacesTaskDeadman)
{
    parameters_t parameters = make_parameters();
    parameters["device.inputs.forward.deadman"] = ParameterValue("turbo");

    const auto config = load(parameters);
    const auto& task = config.topic_tasks.at("drive");
    EXPECT_EQ(task.fields[0].deadman, "turbo");
    EXPECT_EQ(task.publish_deadmans, (std::set<std::string>{"deadman", "turbo"}));
}

TEST(ControllerConfig, ReadsConditions)
{
    parameters_t parameters = make_parameters();
    parameters["device.enables.turbo.condition.comparison"] =
        ParameterValue(std::vector<std::string>{"lt", "eq"});
    parameters["device.enables.turbo.condition.threshold"] = ParameterValue(0.75);

    const auto enables = load(parameters).pad.enables;
    EXPECT_EQ(enables.at("turbo").condition.direction, comparison_direction::BELOW);
    EXPECT_EQ(enables.at("turbo").condition.equality, comparison_equality::EQUAL);
    EXPECT_DOUBLE_EQ(enables.at("turbo").condition.threshold, 0.75);
    EXPECT_EQ(enables.at("deadman").condition.direction, comparison_direction::ABOVE);
    EXPECT_FALSE(enables.at("deadman").condition.equality.has_value());
    EXPECT_DOUBLE_EQ(enables.at("deadman").condition.threshold, 0.5);
}

TEST(ControllerConfig, FollowsFillsInMissingKeys)
{
    parameters_t parameters = make_parameters();
    parameters["device.inputs.slow.follows"] = ParameterValue("inputs.forward");
    parameters["device.inputs.slow.scaling.default"] = ParameterValue(0.2);

    const auto slow = load(parameters).pad.inputs.at("slow");
    EXPECT_EQ(slow.source.axis, 1);
    EXPECT_DOUBLE_EQ(slow.default_scale, 0.2);
    EXPECT_DOUBLE_EQ(slow.enable_scales.at("turbo"), 2.0);
}

TEST(ControllerConfig, FollowsCanCopyOnlyScaling)
{
    parameters_t parameters = make_parameters();
    parameters["device.inputs.turn.axis"] = ParameterValue(3);
    parameters["device.inputs.turn.scaling.follows"] = ParameterValue("inputs.forward.scaling");

    const auto turn = load(parameters).pad.inputs.at("turn");
    EXPECT_EQ(turn.source.axis, 3);
    EXPECT_DOUBLE_EQ(turn.source.deadband, 0.0);
    EXPECT_DOUBLE_EQ(turn.default_scale, 0.5);
}

TEST(ControllerConfig, FollowsDropsTriggerRangeForButton)
{
    parameters_t parameters = make_parameters();
    parameters["device.enables.spare.follows"] = ParameterValue("enables.deadman");
    parameters["device.enables.spare.button"] = ParameterValue(4);

    const auto source = load(parameters).pad.enables.at("spare").source;
    EXPECT_EQ(source.button, 4);
    EXPECT_FALSE(source.axis.has_value());
    EXPECT_FALSE(source.rest.has_value());
    EXPECT_FALSE(source.pressed.has_value());
}

TEST(ControllerConfig, RejectsLoops)
{
    parameters_t parameters = make_parameters();
    parameters["device.inputs.a.follows"] = ParameterValue("inputs.b");
    parameters["device.inputs.b.follows"] = ParameterValue("inputs.a");
    expect_rejected(parameters, "follows itself");

    parameters = make_parameters();
    parameters["device.enables.deadman.dependent"] = ParameterValue("turbo");
    parameters["device.enables.turbo.dependent"] = ParameterValue("deadman");
    expect_rejected(parameters, "loops");
}

TEST(ControllerConfig, RejectsBadPadSettings)
{
    const std::string forward = "device.inputs.forward.";
    expect_override_rejected(forward + "typo", ParameterValue(1), "unknown key typo");
    expect_override_rejected(forward + "button", ParameterValue(1), "either axis or button");
    expect_override_rejected(forward + "axis", ParameterValue(1.5), forward + "axis");
    expect_override_rejected(forward + "rest", ParameterValue(1.0), "both rest and pressed");
    expect_override_rejected(forward + "scaling.missing", ParameterValue(1.0), "no device.enables.missing");
    expect_override_rejected(forward + "deadman", ParameterValue("missing"), "no device.enables.missing");
    expect_override_rejected(forward + "follows", ParameterValue("inputs.missing"), "inputs.missing");
    expect_override_rejected("device.enables.deadman.pressed", ParameterValue(1.0), "can't be the same");
    expect_override_rejected("device.enables.deadman.condition.comparison", ParameterValue("above"),
                             "condition.comparison must be");
    expect_override_rejected("device.enables.deadman.condition.tolerance", ParameterValue(-0.1),
                             "can't be negative");
}

TEST(ControllerConfig, RejectsSharedPriority)
{
    parameters_t parameters = make_parameters();
    parameters["device.enables.fine.button"] = ParameterValue(4);
    parameters["device.enables.fine.priority"] = ParameterValue(1);
    parameters["device.inputs.forward.scaling.fine"] = ParameterValue(0.1);
    expect_rejected(parameters, "same priority");
}

TEST(ControllerConfig, RejectsBadTaskSettings)
{
    const std::string drive = "task.drive.";
    expect_override_rejected(drive + "typo", ParameterValue(1), "unknown key typo");
    expect_override_rejected(drive + "service", ParameterValue("/drive"), "either topic or service");
    expect_override_rejected(drive + "trigger", ParameterValue("turbo"), "only works with service");
    expect_override_rejected(drive + "deadman", ParameterValue("missing"), "no device.enables.missing");
    expect_override_rejected(drive + "message.twist.linear.y", ParameterValue("missing"),
                             "no input or enable called missing");
    expect_override_rejected(drive + "frequency", ParameterValue(0.0), "frequency must be above 0");
    expect_override_rejected(drive + "timeout_ns", ParameterValue(0), "timeout_ns must be above 0");
    expect_override_rejected(drive + "stop_burst", ParameterValue(-1), "stop_burst must be above 0");
}

TEST(ControllerConfig, RejectsMissingSettings)
{
    expect_rejected({}, "no task.* parameters");

    parameters_t parameters = make_parameters();
    parameters.erase("task.drive.interface_type");
    expect_rejected(parameters, "needs interface_type");

    parameters = make_parameters();
    parameters.erase("task.drive.deadman");
    expect_rejected(parameters, "has no deadman");

    parameters = make_parameters();
    parameters.erase("device.inputs.forward.scaling.default");
    expect_rejected(parameters, "needs default");

    parameters = make_parameters();
    add_service_task(parameters);
    parameters.erase("task.lights.trigger");
    expect_rejected(parameters, "task.lights.trigger");
}
