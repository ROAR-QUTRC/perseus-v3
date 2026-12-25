#pragma once

/**
 * @file controller_config.hpp
 * @brief Reads the pad and task YAML into plain structs and checks it.
 *
 * Everything the rest of the node needs is validated here, so a loaded config_t only names
 * inputs and enables that exist. See the package README for the YAML format.
 */

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <rclcpp/parameter_value.hpp>
#include <set>
#include <string>
#include <vector>

namespace controller_config
{
    /** @brief ROS parameters by their full dotted name. */
    using parameters_t = std::map<std::string, rclcpp::ParameterValue>;

    /** @brief One axis or button, and how to turn its raw value into a usable one. */
    struct source_t
    {
        std::optional<int64_t> axis;
        std::optional<int64_t> button;
        std::optional<double> rest;
        std::optional<double> pressed;
        double deadband = 0.0;
        bool invert = false;
    };

    enum class comparison_direction
    {
        ABOVE,
        BELOW,
    };

    enum class comparison_equality
    {
        EQUAL,
        NOT_EQUAL,
    };

    /** @brief When an enable counts as held. At least one of direction and equality is set. */
    struct condition_t
    {
        std::optional<comparison_direction> direction;
        std::optional<comparison_equality> equality;
        double threshold = 0.5;
        double tolerance = 0.0;
    };

    /** @brief Something the operator holds: a deadman, a scaling modifier or a service trigger. */
    struct enable_t
    {
        source_t source;
        condition_t condition;
        int64_t priority = 0;
        std::optional<std::string> dependent;
    };

    /** @brief A value from the pad. Holding an enable in enable_scales replaces default_scale. */
    struct input_t
    {
        source_t source;
        double default_scale = 1.0;
        std::map<std::string, double> enable_scales;
        std::optional<std::string> deadman;
    };

    struct pad_t
    {
        std::string name = "unnamed controller";
        std::map<std::string, enable_t> enables;
        std::map<std::string, input_t> inputs;
    };

    /** @brief Connects one message field to the input or enable that fills it. */
    struct field_t
    {
        std::string path;
        std::optional<size_t> index;
        std::string name;
        bool is_enable = false;
        std::optional<std::string> deadman;
    };

    /** @brief Publishes while any of publish_deadmans is held. */
    struct topic_task_t
    {
        std::string type;
        std::string topic;
        std::vector<field_t> fields;
        std::set<std::string> publish_deadmans;
        double frequency = 20.0;
        int64_t timeout_ns = 500000000;
        int64_t stop_burst = 5;
    };

    /** @brief Calls a service once each time trigger is pressed. */
    struct service_task_t
    {
        std::string type;
        std::string service;
        std::vector<field_t> fields;
        std::string trigger;
        std::optional<std::string> deadman;
    };

    struct config_t
    {
        pad_t pad;
        std::map<std::string, topic_task_t> topic_tasks;
        std::map<std::string, service_task_t> service_tasks;
    };

    /**
     * @brief Parses the device.* and task.* parameters.
     * @throws std::runtime_error if anything is missing, unknown or invalid.
     */
    config_t load(const parameters_t& parameters);
}
