#pragma once

/**
 * @file generic_controller.hpp
 * @brief YAML-driven gamepad node that publishes any ROS message and calls any ROS service.
 */

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <string>
#include <vector>

#include "generic_controller/controller_config.hpp"
#include "generic_controller/runtime_message.hpp"

/**
 * @brief Turns /joy into the topics and service calls described by the config.
 *
 * On every /joy message it publishes each topic task whose deadman is held and calls each service
 * whose trigger was just pressed. Until the first /joy message arrives, or if an axis or button is
 * missing from it, enables are not held and inputs are 0.
 *
 * - controller_config reads and checks the YAML.
 * - RuntimeMessage writes the input values into a message type loaded by name.
 */
class GenericController : public rclcpp::Node
{
public:
    /**
     * @throws std::runtime_error if the config is missing or invalid, or names an unknown type or field.
     */
    explicit GenericController(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    struct topic_output_t
    {
        controller_config::topic_task_t task;
        std::unique_ptr<RuntimeMessage> message;
        rclcpp::GenericPublisher::SharedPtr publisher;
        rclcpp::TimerBase::SharedPtr timeout_timer;
        int64_t stops_remaining = 0;
    };

    struct service_output_t
    {
        controller_config::service_task_t task;
        std::unique_ptr<RuntimeMessage> request;
        rclcpp::GenericClient::SharedPtr client;
        // Starts true so a trigger that is already held when the node starts doesn't call the service.
        bool was_triggered = true;
    };

    static constexpr size_t QUEUE_DEPTH = 10;

    void _create_topic_output(const std::string& name, const controller_config::topic_task_t& task);
    void _create_service_output(const std::string& name, const controller_config::service_task_t& task);
    void _log_fields(const std::vector<controller_config::field_t>& fields) const;

    void _joy_callback(const sensor_msgs::msg::Joy::SharedPtr joy);
    bool _is_joy_live(const topic_output_t& output) const;
    void _update_topic(topic_output_t& output);
    void _update_service(service_output_t& output);

    /** @brief Whether an enable, and the one it depends on, are held. */
    bool _is_held(const std::string& enable_name) const;
    /** @brief The scaled value for a field, or 1 and 0 for an enable. 0 if its deadman isn't held. */
    double _get_value(const controller_config::field_t& field) const;
    /** @brief One value per field, in the same order. */
    std::vector<double> _get_values(const std::vector<controller_config::field_t>& fields) const;
    std::optional<double> _read_source(const controller_config::source_t& source) const;
    double _get_scale(const controller_config::input_t& input) const;

    controller_config::config_t _config;
    sensor_msgs::msg::Joy _joy;
    std::map<std::string, topic_output_t> _topic_outputs;
    std::map<std::string, service_output_t> _service_outputs;

    rclcpp::Time _last_joy_time;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr _joy_subscription;
};
