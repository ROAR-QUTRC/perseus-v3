#include "generic_controller/generic_controller.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <cmath>
#include <functional>
#include <rcl_interfaces/srv/list_parameters.hpp>
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <stdexcept>

using rclcpp::ParameterType;
namespace introspection = rosidl_typesupport_introspection_cpp;

GenericController::GenericController(const rclcpp::NodeOptions& options)
    : rclcpp::Node("generic_controller", options)
{
    _parse_device();
    const std::optional<takeover_t> takeover = _parse_tasks();
    _log_bindings();

    for (const auto& [name, task] : _tasks)
    {
        _create_runtime(name, task);
    }
    if (takeover)
    {
        _create_takeover(*takeover);
    }

    _last_joy_time = now();
    _joy_subscription = create_subscription<sensor_msgs::msg::Joy>(
        "joy", QUEUE_DEPTH, std::bind(&GenericController::_joy_callback, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "Generic controller initialized");
}

GenericController::MessageBuffer::MessageBuffer(const introspection::MessageMembers* members)
    : _members(members),
      _storage((members->size_of_ + sizeof(std::max_align_t) - 1) / sizeof(std::max_align_t))
{
    _members->init_function(_storage.data(), rosidl_runtime_cpp::MessageInitialization::ALL);
}

GenericController::MessageBuffer::~MessageBuffer()
{
    _members->fini_function(_storage.data());
}

uint8_t* GenericController::MessageBuffer::get_data()
{
    return reinterpret_cast<uint8_t*>(_storage.data());
}

void GenericController::_parse_device()
{
    if (!get_parameter("device.name", _device_name))
    {
        _device_name = "unnamed controller";
    }

    _deadman = _parse_binding("device.deadman");
    for (const auto& enable : _get_children("device.enables"))
    {
        _enables[enable] = _parse_binding("device.enables." + enable);
    }
}

std::optional<GenericController::takeover_t> GenericController::_parse_tasks()
{
    for (const auto& task_name : _get_children("task"))
    {
        _tasks[task_name] = _parse_task(task_name);
    }
    if (_tasks.empty())
    {
        throw std::runtime_error("no task.* parameters: pass an output file");
    }

    std::optional<takeover_t> takeover;
    for (const auto& [name, task] : _tasks)
    {
        _bind_task(name, task);
        if (!task.takeover)
        {
            continue;
        }
        if (takeover)
        {
            throw std::runtime_error("more than one task sets takeover");
        }
        takeover = task.takeover;
    }
    return takeover;
}

void GenericController::_log_bindings() const
{
    RCLCPP_INFO(get_logger(), "%s: deadman on %s %ld", _device_name.c_str(),
                _deadman.axis ? "axis" : "button", _deadman.axis ? *_deadman.axis : *_deadman.button);
    for (const auto& [name, task] : _tasks)
    {
        RCLCPP_INFO(get_logger(), "%s: task '%s' -> %s [%s] at %.1f Hz", _device_name.c_str(),
                    name.c_str(), task.topic.c_str(), task.type.c_str(), task.frequency);
        for (const auto& field : task.fields)
        {
            const binding_t& binding = _bindings.at(name).at(field.control);
            const std::string path =
                field.index ? field.path + "[" + std::to_string(*field.index) + "]" : field.path;
            RCLCPP_INFO(get_logger(), "  %s <- %s (%s %ld)", path.c_str(), field.control.c_str(),
                        binding.axis ? "axis" : "button", binding.axis ? *binding.axis : *binding.button);
        }
    }
}

void GenericController::_create_runtime(const std::string& task_name, const task_t& task)
{
    auto runtime = std::make_unique<task_runtime_t>();
    _load_typesupport(*runtime, task.type);
    _prepare_fields(*runtime, task);

    size_t stamp_offset = 0;
    const auto* stamp = _find_member(runtime->members, "header.stamp", stamp_offset);
    if (stamp && stamp->type_id_ == introspection::ROS_TYPE_MESSAGE && !stamp->is_array_)
    {
        runtime->stamp_offset = stamp_offset;
    }

    const auto timer_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / task.frequency));
    runtime->publisher = create_generic_publisher(task.topic, task.type, rclcpp::QoS(QUEUE_DEPTH));
    runtime->timer = create_wall_timer(timer_period,
                                       [this, task_name]()
                                       {
                                           if (!_is_joy_live(_tasks.at(task_name)))
                                           {
                                               _publish_task(task_name);
                                           }
                                       });

    _runtimes[task_name] = std::move(runtime);
}

void GenericController::_load_typesupport(task_runtime_t& runtime, const std::string& type)
{
    runtime.introspection_library =
        rclcpp::get_typesupport_library(type, introspection::typesupport_identifier);
    const auto* introspection_typesupport = rclcpp::get_message_typesupport_handle(
        type, introspection::typesupport_identifier, *runtime.introspection_library);
    runtime.members =
        static_cast<const introspection::MessageMembers*>(introspection_typesupport->data);

    runtime.cpp_library = rclcpp::get_typesupport_library(type, "rosidl_typesupport_cpp");
    const auto* cpp_typesupport =
        rclcpp::get_message_typesupport_handle(type, "rosidl_typesupport_cpp", *runtime.cpp_library);
    runtime.serializer = std::make_unique<rclcpp::SerializationBase>(cpp_typesupport);

    runtime.message = std::make_unique<MessageBuffer>(runtime.members);
}

void GenericController::_prepare_fields(task_runtime_t& runtime, const task_t& task)
{
    uint8_t* const base = runtime.message->get_data();
    for (const auto& field : task.fields)
    {
        size_t offset = 0;
        const auto* member = _find_member(runtime.members, field.path, offset);
        _validate_field(member, task.type, field);
        if (!field.index)
        {
            continue;
        }
        const bool is_fixed_size = member->array_size_ > 0 && !member->is_upper_bound_;
        if (!is_fixed_size && member->size_function(base + offset) <= *field.index)
        {
            member->resize_function(base + offset, *field.index + 1);
        }
    }

    for (const auto& field : task.fields)
    {
        size_t offset = 0;
        runtime.targets.push_back(_get_field_target(runtime, field));
        runtime.types.push_back(_find_member(runtime.members, field.path, offset)->type_id_);
    }
}

void GenericController::_validate_field(const introspection::MessageMember* member,
                                        const std::string& type, const field_t& field)
{
    if (!member)
    {
        throw std::runtime_error(type + " has no field " + field.path);
    }
    if (member->type_id_ != introspection::ROS_TYPE_DOUBLE &&
        member->type_id_ != introspection::ROS_TYPE_FLOAT)
    {
        throw std::runtime_error(type + ": " + field.path + " is not a float or double field");
    }
    if (member->is_array_ && !field.index)
    {
        throw std::runtime_error(type + ": " + field.path + " is an array, give a list");
    }
    if (!member->is_array_ && field.index)
    {
        throw std::runtime_error(type + ": " + field.path + " is not an array");
    }
    if (field.index && member->array_size_ > 0 && *field.index >= member->array_size_)
    {
        throw std::runtime_error(type + ": " + field.path + " holds at most " +
                                 std::to_string(member->array_size_));
    }
}

const introspection::MessageMember* GenericController::_find_member(
    const introspection::MessageMembers* members, const std::string& path, size_t& offset)
{
    offset = 0;
    size_t start = 0;
    while (true)
    {
        const size_t dot = path.find('.', start);
        const std::string name =
            path.substr(start, dot == std::string::npos ? std::string::npos : dot - start);

        const introspection::MessageMember* member = nullptr;
        for (uint32_t i = 0; i < members->member_count_; ++i)
        {
            if (name == members->members_[i].name_)
            {
                member = &members->members_[i];
                break;
            }
        }
        if (!member)
        {
            return nullptr;
        }

        offset += member->offset_;
        if (dot == std::string::npos)
        {
            return member;
        }
        if (member->type_id_ != introspection::ROS_TYPE_MESSAGE || member->is_array_)
        {
            return nullptr;
        }
        members = static_cast<const introspection::MessageMembers*>(member->members_->data);
        start = dot + 1;
    }
}

uint8_t* GenericController::_get_field_target(task_runtime_t& runtime, const field_t& field)
{
    size_t offset = 0;
    const auto* member = _find_member(runtime.members, field.path, offset);
    uint8_t* const target = runtime.message->get_data() + offset;
    if (!field.index)
    {
        return target;
    }
    return static_cast<uint8_t*>(member->get_function(target, *field.index));
}

void GenericController::_create_takeover(const takeover_t& takeover)
{
    _armed_publisher = create_publisher<std_msgs::msg::Bool>(
        ARMED_TOPIC, rclcpp::QoS(LATCHED_QUEUE_DEPTH).reliable().transient_local());
    _lock_publisher = create_publisher<std_msgs::msg::Bool>(takeover.lock_topic, QUEUE_DEPTH);
    _set_mode(control_mode::MANUAL);

    _arm_service = create_service<trigger_t>(
        takeover.arm_service, std::bind(&GenericController::_arm_callback, this,
                                        std::placeholders::_1, std::placeholders::_2));
    _take_control_service = create_service<trigger_t>(
        takeover.take_control_service, std::bind(&GenericController::_take_control_callback, this,
                                                 std::placeholders::_1, std::placeholders::_2));
    _safety_timer =
        create_wall_timer(SAFETY_INTERVAL, std::bind(&GenericController::_safety_callback, this));
}

void GenericController::_set_mode(control_mode mode)
{
    _mode = mode;
    std_msgs::msg::Bool armed;
    armed.data = mode == control_mode::AUTONOMY;
    _armed_publisher->publish(armed);

    std_msgs::msg::Bool lock;
    lock.data = !armed.data;
    _lock_publisher->publish(lock);
}

void GenericController::_safety_callback()
{
    std_msgs::msg::Bool lock;
    lock.data = _mode != control_mode::AUTONOMY;
    _lock_publisher->publish(lock);

    if (count_publishers(ARMED_TOPIC) > 1)
    {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), DUPLICATE_WARNING_PERIOD_MS,
                              "Another generic_controller is running: whichever is in manual "
                              "locks navigation out - stop one of them");
    }
}

void GenericController::_arm_callback(const std::shared_ptr<trigger_t::Request> /*request*/,
                                      std::shared_ptr<trigger_t::Response> response)
{
    if (_mode == control_mode::AUTONOMY)
    {
        response->success = true;
        response->message = "already armed";
        return;
    }
    const bool is_joy_fresh =
        _last_joy && (now() - _last_joy_time) < rclcpp::Duration(JOY_STALE_TIME);
    if (is_joy_fresh && _is_held(_deadman))
    {
        response->success = false;
        response->message = "release the deadman first";
        return;
    }

    for (const auto& [name, runtime] : _runtimes)
    {
        runtime->stops_remaining = 1;
        _publish_task(name);
    }
    _set_mode(control_mode::AUTONOMY);
    RCLCPP_INFO(get_logger(), "Autonomy armed");
    response->success = true;
    response->message = "autonomy armed: the gamepad is silent until the deadman is held";
}

void GenericController::_take_control_callback(
    const std::shared_ptr<trigger_t::Request> /*request*/,
    std::shared_ptr<trigger_t::Response> response)
{
    if (_mode == control_mode::AUTONOMY)
    {
        RCLCPP_WARN(get_logger(), "Operator took control (console)");
        _set_mode(control_mode::MANUAL);
        for (const auto& [name, task] : _tasks)
        {
            _runtimes.at(name)->stops_remaining = task.stop_burst;
            _publish_task(name);
        }
    }
    response->success = true;
    response->message = "manual: autonomy is locked out; the gamepad drives while the deadman is held";
}

void GenericController::_joy_callback(const sensor_msgs::msg::Joy::SharedPtr joy)
{
    _last_joy = *joy;
    _last_joy_time = now();

    for (const auto& [name, task] : _tasks)
    {
        _publish_task(name);
    }
}

bool GenericController::_is_joy_live(const task_t& task) const
{
    return _last_joy && (now() - _last_joy_time).nanoseconds() < task.timeout_ns;
}

void GenericController::_publish_task(const std::string& task_name)
{
    const task_t& task = _tasks.at(task_name);
    task_runtime_t& runtime = *_runtimes.at(task_name);

    const bool is_held = _is_joy_live(task) && _is_held(_deadman);
    if (_mode == control_mode::AUTONOMY)
    {
        if (!is_held)
        {
            return;
        }
        RCLCPP_WARN(get_logger(), "Operator took control (deadman)");
        _set_mode(control_mode::MANUAL);
    }

    if (is_held)
    {
        runtime.stops_remaining = task.stop_burst;
    }
    else if (runtime.stops_remaining > 0)
    {
        --runtime.stops_remaining;
    }
    else
    {
        return;
    }

    const std::map<std::string, double> values =
        is_held ? _compute_values(task_name, task) : std::map<std::string, double>{};
    _write_message(runtime, task, values);

    rclcpp::SerializedMessage serialized;
    runtime.serializer->serialize_message(runtime.message->get_data(), &serialized);
    runtime.publisher->publish(serialized);
}

std::map<std::string, double> GenericController::_compute_values(const std::string& task_name,
                                                                 const task_t& task) const
{
    std::map<std::string, double> values;
    for (const auto& [control, binding] : _bindings.at(task_name))
    {
        values[control] = _read_binding(binding) * _get_scale(binding, task);
    }
    return values;
}

double GenericController::_get_scale(const binding_t& binding, const task_t& task) const
{
    for (const auto& enable : task.enables)
    {
        if (binding.scaling.contains(enable) && _is_held(_enables.at(enable)))
        {
            return binding.scaling.at(enable);
        }
    }
    return binding.scaling.at(DEFAULT_SCALING);
}

void GenericController::_write_message(task_runtime_t& runtime, const task_t& task,
                                       const std::map<std::string, double>& values) const
{
    for (size_t i = 0; i < task.fields.size(); ++i)
    {
        const auto found = values.find(task.fields[i].control);
        const double value = found == values.end() ? 0.0 : found->second;
        if (runtime.types[i] == introspection::ROS_TYPE_FLOAT)
        {
            *reinterpret_cast<float*>(runtime.targets[i]) = static_cast<float>(value);
        }
        else
        {
            *reinterpret_cast<double*>(runtime.targets[i]) = value;
        }
    }
    if (runtime.stamp_offset)
    {
        *reinterpret_cast<builtin_interfaces::msg::Time*>(runtime.message->get_data() +
                                                          *runtime.stamp_offset) = now();
    }
}

double GenericController::_read_binding(const binding_t& binding) const
{
    double value = 0.0;
    if (binding.axis && static_cast<size_t>(*binding.axis) < _last_joy->axes.size())
    {
        value = _last_joy->axes[*binding.axis];
    }
    else if (binding.button && static_cast<size_t>(*binding.button) < _last_joy->buttons.size())
    {
        value = _last_joy->buttons[*binding.button];
    }

    if (binding.rest && binding.pressed)
    {
        value = (value - *binding.rest) / (*binding.pressed - *binding.rest);
    }
    if (std::abs(value) < binding.deadband)
    {
        value = 0.0;
    }
    if (binding.invert)
    {
        value = -value;
    }
    return value;
}

bool GenericController::_is_held(const binding_t& binding) const
{
    return _read_binding(binding) >= binding.threshold;
}

GenericController::task_t GenericController::_parse_task(const std::string& task_name) const
{
    const std::string prefix = "task." + task_name + ".";
    task_t task;
    task.type = get_parameter(prefix + "interface_type").as_string();
    task.topic = get_parameter(prefix + "topic").as_string();
    get_parameter(prefix + "frequency", task.frequency);
    get_parameter(prefix + "timeout_ns", task.timeout_ns);
    get_parameter(prefix + "stop_burst", task.stop_burst);

    if (!_get_children(prefix + "takeover").empty())
    {
        const std::string takeover_prefix = prefix + "takeover.";
        task.takeover = takeover_t{get_parameter(takeover_prefix + "lock_topic").as_string(),
                                   get_parameter(takeover_prefix + "arm_service").as_string(),
                                   get_parameter(takeover_prefix + "take_control_service").as_string()};
    }

    std::vector<std::string> enables;
    if (get_parameter(prefix + "enables", enables))
    {
        task.enables.insert(enables.begin(), enables.end());
    }

    _parse_message(prefix + "message", "", task);
    return task;
}

void GenericController::_parse_message(const std::string& parameter, const std::string& path,
                                       task_t& task) const
{
    if (has_parameter(parameter))
    {
        const rclcpp::Parameter entry = get_parameter(parameter);
        if (entry.get_type() == ParameterType::PARAMETER_STRING_ARRAY)
        {
            const std::vector<std::string> controls = entry.as_string_array();
            for (size_t i = 0; i < controls.size(); ++i)
            {
                task.fields.push_back({path, i, controls[i]});
            }
        }
        else
        {
            task.fields.push_back({path, std::nullopt, entry.as_string()});
        }
        return;
    }
    for (const auto& key : _get_children(parameter))
    {
        _parse_message(parameter + "." + key, path.empty() ? key : path + "." + key, task);
    }
}

void GenericController::_bind_task(const std::string& task_name, const task_t& task)
{
    for (const auto& enable : task.enables)
    {
        if (!_enables.contains(enable))
        {
            throw std::runtime_error(_device_name + " has no device.enables." + enable +
                                     " (task " + task_name + " uses it)");
        }
    }

    auto& bindings = _bindings[task_name];
    for (const auto& field : task.fields)
    {
        if (bindings.contains(field.control))
        {
            continue;
        }
        const std::string parameter = "device." + task_name + "." + field.control;
        bindings[field.control] = _parse_binding(parameter);
        if (!bindings[field.control].scaling.contains(DEFAULT_SCALING))
        {
            throw std::runtime_error(parameter + " needs scaling." + DEFAULT_SCALING);
        }
    }
}

GenericController::binding_t GenericController::_parse_binding(const std::string& parameter) const
{
    if (_get_children(parameter).empty())
    {
        throw std::runtime_error(_device_name + " does not bind " + parameter);
    }

    const std::string prefix = parameter + ".";
    binding_t binding;
    int64_t index = 0;
    if (get_parameter(prefix + "axis", index))
    {
        binding.axis = index;
    }
    if (get_parameter(prefix + "button", index))
    {
        binding.button = index;
    }
    double value = 0.0;
    if (get_parameter(prefix + "rest", value))
    {
        binding.rest = value;
    }
    if (get_parameter(prefix + "pressed", value))
    {
        binding.pressed = value;
    }
    get_parameter(prefix + "deadband", binding.deadband);
    get_parameter(prefix + "invert", binding.invert);
    get_parameter(prefix + "threshold", binding.threshold);
    get_parameters(prefix + "scaling", binding.scaling);

    if (!binding.axis && !binding.button)
    {
        throw std::runtime_error(parameter + " needs axis or button");
    }
    return binding;
}

std::vector<std::string> GenericController::_get_children(const std::string& prefix) const
{
    std::set<std::string> keys;
    const std::string dotted_prefix = prefix + ".";
    const auto names =
        list_parameters({prefix}, rcl_interfaces::srv::ListParameters::Request::DEPTH_RECURSIVE).names;
    for (const auto& name : names)
    {
        if (name.rfind(dotted_prefix, 0) != 0)
        {
            continue;
        }
        const std::string suffix = name.substr(dotted_prefix.size());
        keys.insert(suffix.substr(0, suffix.find('.')));
    }
    return {keys.begin(), keys.end()};
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions node_options{};
    node_options.allow_undeclared_parameters(true);
    node_options.automatically_declare_parameters_from_overrides(true);
    try
    {
        RCLCPP_INFO(rclcpp::get_logger("main"), "Starting generic controller node");
        auto node = std::make_shared<GenericController>(node_options);
        rclcpp::spin(node);
    }
    catch (const std::exception& error)
    {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Error running generic controller: %s", error.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
