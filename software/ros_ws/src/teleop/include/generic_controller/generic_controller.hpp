#pragma once

/**
 * @file generic_controller.hpp
 * @brief YAML-driven gamepad controller that publishes any ROS message type.
 */

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/typesupport_helpers.hpp>
#include <rcpputils/shared_library.hpp>
#include <rosidl_typesupport_introspection_cpp/field_types.hpp>
#include <rosidl_typesupport_introspection_cpp/identifier.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <set>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <vector>

/**
 * @brief Turns /joy into the messages described by the task.* parameters.
 *
 * A pad file binds controller inputs to named controls under device.*, and each task
 * under task.* mirrors a ROS message with control names as its leaves. Message types
 * are loaded at runtime through introspection typesupport and published with a
 * GenericPublisher. See the package README for the config format.
 */
class GenericController : public rclcpp::Node
{
public:
    /**
     * @brief Parses the device and task parameters and creates one publisher per task.
     * @throws std::runtime_error if the config is missing or invalid, or names an unknown type or field.
     */
    explicit GenericController(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    struct takeover_t
    {
        std::string lock_topic;
        std::string arm_service;
        std::string take_control_service;
    };

    struct field_t
    {
        std::string path;
        std::optional<size_t> index;
        std::string control;
    };

    struct task_t
    {
        std::string type;
        std::string topic;
        double frequency = 20.0;
        int64_t timeout_ns = 500000000;
        int64_t stop_burst = 5;
        std::optional<takeover_t> takeover;
        std::set<std::string> enables;
        std::vector<field_t> fields;
    };

    struct binding_t
    {
        std::optional<int64_t> axis;
        std::optional<int64_t> button;
        std::optional<double> rest;
        std::optional<double> pressed;
        double deadband = 0.0;
        bool invert = false;
        double threshold = 0.5;
        std::map<std::string, double> scaling;
    };

    /**
     * @brief Owns one message of a runtime-loaded type, built and destroyed by its typesupport.
     */
    class MessageBuffer
    {
    public:
        explicit MessageBuffer(const rosidl_typesupport_introspection_cpp::MessageMembers* members);
        ~MessageBuffer();
        MessageBuffer(const MessageBuffer&) = delete;
        MessageBuffer& operator=(const MessageBuffer&) = delete;

        uint8_t* get_data();

    private:
        const rosidl_typesupport_introspection_cpp::MessageMembers* _members;
        std::vector<std::max_align_t> _storage;
    };

    struct task_runtime_t
    {
        std::shared_ptr<rcpputils::SharedLibrary> cpp_library;
        std::shared_ptr<rcpputils::SharedLibrary> introspection_library;
        const rosidl_typesupport_introspection_cpp::MessageMembers* members = nullptr;
        std::unique_ptr<rclcpp::SerializationBase> serializer;
        std::unique_ptr<MessageBuffer> message;
        std::vector<uint8_t*> targets;
        std::vector<uint8_t> types;
        std::optional<size_t> stamp_offset;
        rclcpp::GenericPublisher::SharedPtr publisher;
        rclcpp::TimerBase::SharedPtr timer;
        int64_t stops_remaining = 0;
    };

    enum class control_mode
    {
        MANUAL,
        AUTONOMY,
    };

    using trigger_t = std_srvs::srv::Trigger;

    static constexpr auto SAFETY_INTERVAL = std::chrono::milliseconds(100);
    static constexpr auto JOY_STALE_TIME = std::chrono::milliseconds(500);
    static constexpr int DUPLICATE_WARNING_PERIOD_MS = 5000;
    static constexpr size_t QUEUE_DEPTH = 10;
    static constexpr size_t LATCHED_QUEUE_DEPTH = 1;
    static constexpr const char* ARMED_TOPIC = "/teleop/autonomy_armed";
    static constexpr const char* DEFAULT_SCALING = "default";

    std::vector<std::string> _get_children(const std::string& prefix) const;

    void _parse_device();
    std::optional<takeover_t> _parse_tasks();
    task_t _parse_task(const std::string& task_name) const;
    void _parse_message(const std::string& parameter, const std::string& path, task_t& task) const;
    binding_t _parse_binding(const std::string& parameter) const;
    void _bind_task(const std::string& task_name, const task_t& task);
    void _log_bindings() const;

    void _create_runtime(const std::string& task_name, const task_t& task);
    static void _load_typesupport(task_runtime_t& runtime, const std::string& type);
    static void _prepare_fields(task_runtime_t& runtime, const task_t& task);
    static void _validate_field(const rosidl_typesupport_introspection_cpp::MessageMember* member,
                                const std::string& type, const field_t& field);
    static const rosidl_typesupport_introspection_cpp::MessageMember*
    _find_member(const rosidl_typesupport_introspection_cpp::MessageMembers* members,
                 const std::string& path, size_t& offset);
    static uint8_t* _get_field_target(task_runtime_t& runtime, const field_t& field);
    void _create_takeover(const takeover_t& takeover);

    void _joy_callback(const sensor_msgs::msg::Joy::SharedPtr joy);
    double _read_binding(const binding_t& binding) const;
    bool _is_held(const binding_t& binding) const;
    bool _is_joy_live(const task_t& task) const;
    void _publish_task(const std::string& task_name);
    std::map<std::string, double> _compute_values(const std::string& task_name,
                                                  const task_t& task) const;
    double _get_scale(const binding_t& binding, const task_t& task) const;
    void _write_message(task_runtime_t& runtime, const task_t& task,
                        const std::map<std::string, double>& values) const;

    void _set_mode(control_mode mode);
    void _safety_callback();
    void _arm_callback(const std::shared_ptr<trigger_t::Request> request,
                       std::shared_ptr<trigger_t::Response> response);
    void _take_control_callback(const std::shared_ptr<trigger_t::Request> request,
                                std::shared_ptr<trigger_t::Response> response);

    std::string _device_name;
    binding_t _deadman;
    std::map<std::string, binding_t> _enables;
    std::map<std::string, task_t> _tasks;
    std::map<std::string, std::map<std::string, binding_t>> _bindings;
    std::map<std::string, std::unique_ptr<task_runtime_t>> _runtimes;

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr _joy_subscription;
    std::optional<sensor_msgs::msg::Joy> _last_joy;
    rclcpp::Time _last_joy_time;

    control_mode _mode = control_mode::MANUAL;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr _armed_publisher;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr _lock_publisher;
    rclcpp::Service<trigger_t>::SharedPtr _arm_service;
    rclcpp::Service<trigger_t>::SharedPtr _take_control_service;
    rclcpp::TimerBase::SharedPtr _safety_timer;
};
