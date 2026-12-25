/**
 * @file test_runtime_message.cpp
 * @brief Tests writing values into types loaded by name, without starting a node.
 */

#include <gtest/gtest.h>

#include <actuator_msgs/msg/actuators.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <stdexcept>

#include "generic_controller/runtime_message.hpp"

using controller_config::field_t;

static constexpr const char* TWIST = "geometry_msgs/msg/TwistStamped";
static constexpr const char* ACTUATORS = "actuator_msgs/msg/Actuators";
static constexpr const char* COVARIANCE = "geometry_msgs/msg/PoseWithCovariance";
static constexpr const char* SET_BOOL = "std_srvs/srv/SetBool";

static field_t make_input_field(const std::string& path, const std::string& name = "input",
                                const std::optional<size_t>& index = std::nullopt)
{
    return {path, index, name, false, std::nullopt};
}

static field_t make_enable_field(const std::string& path)
{
    return {path, std::nullopt, "enable", true, std::nullopt};
}

static void expect_rejected(const std::string& type, const field_t& field, const std::string& reason)
{
    SCOPED_TRACE(type + ": " + field.path);
    try
    {
        const RuntimeMessage message(type, interface_kind::MESSAGE, {field});
        ADD_FAILURE() << "accepted, expected: " << reason;
    }
    catch (const std::runtime_error& error)
    {
        EXPECT_NE(std::string(error.what()).find(reason), std::string::npos)
            << "expected: " << reason << "\nactual: " << error.what();
    }
}

TEST(RuntimeMessage, WritesNestedFieldsAndStamp)
{
    RuntimeMessage message(
        TWIST, interface_kind::MESSAGE,
        {make_input_field("twist.linear.x", "forward"), make_input_field("twist.angular.z", "turn")});
    message.write(rclcpp::Time(12, 34), {1.5, -0.25});

    const auto& twist = *static_cast<geometry_msgs::msg::TwistStamped*>(message.get_data());
    EXPECT_DOUBLE_EQ(twist.twist.linear.x, 1.5);
    EXPECT_DOUBLE_EQ(twist.twist.angular.z, -0.25);
    EXPECT_DOUBLE_EQ(twist.twist.linear.y, 0.0);
    EXPECT_EQ(twist.header.stamp.sec, 12);
    EXPECT_EQ(twist.header.stamp.nanosec, 34u);
}

TEST(RuntimeMessage, SerializesLikeANormalMessage)
{
    RuntimeMessage message(TWIST, interface_kind::MESSAGE, {make_input_field("twist.linear.x")});
    message.write(rclcpp::Time(12, 34), {1.5});
    const rclcpp::SerializedMessage serialized = message.serialize();

    geometry_msgs::msg::TwistStamped received;
    rclcpp::Serialization<geometry_msgs::msg::TwistStamped>().deserialize_message(&serialized, &received);
    EXPECT_EQ(received, *static_cast<geometry_msgs::msg::TwistStamped*>(message.get_data()));
    EXPECT_DOUBLE_EQ(received.twist.linear.x, 1.5);
}

TEST(RuntimeMessage, ResizesDynamicArrays)
{
    RuntimeMessage message(ACTUATORS, interface_kind::MESSAGE,
                           {make_input_field("velocity", "lift", 0), make_input_field("velocity", "tilt", 1)});
    message.write(rclcpp::Time(0, 0), {0.5, -1.0});

    const auto& actuators = *static_cast<actuator_msgs::msg::Actuators*>(message.get_data());
    ASSERT_EQ(actuators.velocity.size(), 2u);
    EXPECT_DOUBLE_EQ(actuators.velocity[0], 0.5);
    EXPECT_DOUBLE_EQ(actuators.velocity[1], -1.0);
    EXPECT_TRUE(actuators.normalized.empty());
}

TEST(RuntimeMessage, WritesServiceRequests)
{
    RuntimeMessage request(SET_BOOL, interface_kind::SERVICE_REQUEST, {make_enable_field("data")});
    const auto& set_bool = *static_cast<std_srvs::srv::SetBool::Request*>(request.get_data());

    request.write(rclcpp::Time(0, 0), {1.0});
    EXPECT_TRUE(set_bool.data);
    request.write(rclcpp::Time(0, 0), {0.0});
    EXPECT_FALSE(set_bool.data);
    EXPECT_THROW(request.serialize(), std::logic_error);
}

TEST(RuntimeMessage, NeedsOneValuePerField)
{
    RuntimeMessage message(TWIST, interface_kind::MESSAGE, {make_input_field("twist.linear.x")});
    EXPECT_THROW(message.write(rclcpp::Time(0, 0), {}), std::invalid_argument);
    EXPECT_THROW(message.write(rclcpp::Time(0, 0), {1.0, 2.0}), std::invalid_argument);
}

TEST(RuntimeMessage, RejectsUnknownType)
{
    EXPECT_THROW(RuntimeMessage("geometry_msgs/msg/Missing", interface_kind::MESSAGE, {}),
                 std::runtime_error);
    EXPECT_THROW(RuntimeMessage("missing_msgs/msg/Missing", interface_kind::MESSAGE, {}),
                 std::runtime_error);
}

TEST(RuntimeMessage, RejectsFieldsThatDoNotFit)
{
    expect_rejected(TWIST, make_input_field("twist.linear.w"), "has no field");
    expect_rejected(TWIST, make_input_field("header.frame_id"), "not a float or double");
    expect_rejected(TWIST, make_input_field("twist.linear"), "not a float or double");
    expect_rejected(TWIST, make_enable_field("twist.linear.x"), "not a bool");
    expect_rejected(TWIST, make_input_field("twist.linear.x", "input", 0), "is not an array");
    expect_rejected(ACTUATORS, make_input_field("velocity"), "is an array");
    expect_rejected(COVARIANCE, make_input_field("covariance", "input", 36), "holds at most 36");
}
