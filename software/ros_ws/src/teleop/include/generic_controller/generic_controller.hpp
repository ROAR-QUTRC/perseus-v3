#pragma once

#include <chrono>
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

class GenericController : public rclcpp::Node
{
public:
    explicit GenericController(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    struct TakeoverDef
    {
        std::string lock_topic;
        std::string arm_service;
        std::string take_control_service;
    };

    struct FieldDef
    {
        std::string path;
        std::optional<size_t> index;
        std::string control;
    };

    struct TaskDef
    {
        std::string type;
        std::string topic;
        double frequency = 20.0;
        int64_t timeout_ns = 500000000;
        int64_t stop_burst = 5;
        std::optional<TakeoverDef> takeover;
        std::set<std::string> enables;
        std::vector<FieldDef> fields;
    };

    struct BindingDef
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

    struct TaskRuntime
    {
        ~TaskRuntime();

        std::shared_ptr<rcpputils::SharedLibrary> cpp_library;
        std::shared_ptr<rcpputils::SharedLibrary> introspection_library;
        const rosidl_typesupport_introspection_cpp::MessageMembers* members = nullptr;
        std::unique_ptr<rclcpp::SerializationBase> serializer;
        std::vector<std::max_align_t> buffer;
        std::vector<uint8_t*> targets;
        std::vector<uint8_t> types;
        std::optional<size_t> stamp_offset;
        rclcpp::GenericPublisher::SharedPtr publisher;
        rclcpp::TimerBase::SharedPtr timer;
        int64_t stops_remaining = 0;
    };

    enum class Mode
    {
        MANUAL,
        AUTONOMY,
    };

    using Trigger = std_srvs::srv::Trigger;

    static constexpr auto SAFETY_INTERVAL = std::chrono::milliseconds(100);
    static constexpr auto JOY_STALE_TIME = std::chrono::milliseconds(500);
    static constexpr const char* ARMED_TOPIC = "/teleop/autonomy_armed";

    std::vector<std::string> _children(const std::string& prefix) const;

    TaskDef _parse_task(const std::string& task);
    void _parse_message(const std::string& param, const std::string& path, TaskDef& task);
    BindingDef _parse_binding(const std::string& param);
    void _bind_task(const std::string& task_name, const TaskDef& task);
    void _create_runtime(const std::string& task_name, const TaskDef& task);
    void _create_takeover(const TakeoverDef& takeover);

    void _joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg);
    double _read(const BindingDef& binding) const;
    bool _held(const BindingDef& binding) const;
    bool _joy_live(const TaskDef& task) const;
    void _publish_task(const std::string& task_name);
    static const rosidl_typesupport_introspection_cpp::MessageMember*
    _find_member(const rosidl_typesupport_introspection_cpp::MessageMembers* members,
                 const std::string& path, size_t& offset);
    static uint8_t* _field_target(TaskRuntime& runtime, const FieldDef& field);

    void _set_mode(Mode mode);
    void _safety_callback();
    void _arm_callback(const std::shared_ptr<Trigger::Request> request,
                       std::shared_ptr<Trigger::Response> response);
    void _take_control_callback(const std::shared_ptr<Trigger::Request> request,
                                std::shared_ptr<Trigger::Response> response);

    std::string _device_name;
    BindingDef _deadman;
    std::map<std::string, BindingDef> _enables;
    std::map<std::string, TaskDef> _tasks;
    std::map<std::string, std::map<std::string, BindingDef>> _bindings;
    std::map<std::string, std::unique_ptr<TaskRuntime>> _runtimes;

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr _joy_subscription;
    std::optional<sensor_msgs::msg::Joy> _last_joy;
    rclcpp::Time _last_joy_time;

    Mode _mode = Mode::MANUAL;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr _armed_publisher;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr _lock_publisher;
    rclcpp::Service<Trigger>::SharedPtr _arm_service;
    rclcpp::Service<Trigger>::SharedPtr _take_control_service;
    rclcpp::TimerBase::SharedPtr _safety_timer;
};
