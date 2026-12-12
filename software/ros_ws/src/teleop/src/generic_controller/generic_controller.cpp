#include "generic_controller/generic_controller.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <cmath>
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <stdexcept>

using rclcpp::ParameterType;
namespace intro = rosidl_typesupport_introspection_cpp;

GenericController::GenericController(const rclcpp::NodeOptions& options)
    : rclcpp::Node("generic_controller", options)
{
    if (!get_parameter("device.name", _device_name))
    {
        _device_name = "unnamed controller";
    }

    _deadman = _parse_binding("device.deadman");
    for (const auto& enable : _children("device.enables"))
    {
        _enables[enable] = _parse_binding("device.enables." + enable);
    }

    for (const auto& task : _children("task"))
    {
        _tasks[task] = _parse_task(task);
    }
    if (_tasks.empty())
    {
        throw std::runtime_error("no task.* parameters: pass an output file");
    }

    std::optional<TakeoverDef> takeover;
    for (const auto& [name, task] : _tasks)
    {
        _bind_task(name, task);
        if (task.takeover)
        {
            if (takeover)
            {
                throw std::runtime_error("more than one task sets takeover");
            }
            takeover = task.takeover;
        }
    }

    RCLCPP_INFO(get_logger(), "%s: deadman on %s %ld", _device_name.c_str(),
                _deadman.axis ? "axis" : "button", _deadman.axis ? *_deadman.axis : *_deadman.button);
    for (const auto& [name, task] : _tasks)
    {
        RCLCPP_INFO(get_logger(), "%s: task '%s' -> %s [%s] at %.1f Hz", _device_name.c_str(),
                    name.c_str(), task.topic.c_str(), task.type.c_str(), task.frequency);
        for (const auto& field : task.fields)
        {
            const auto& b = _bindings.at(name).at(field.control);
            const std::string path =
                field.index ? field.path + "[" + std::to_string(*field.index) + "]" : field.path;
            RCLCPP_INFO(get_logger(), "  %s <- %s (%s %ld)", path.c_str(), field.control.c_str(),
                        b.axis ? "axis" : "button", b.axis ? *b.axis : *b.button);
        }
    }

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
        "joy", 10, std::bind(&GenericController::_joy_callback, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "Generic controller initialized");
}

GenericController::TaskRuntime::~TaskRuntime()
{
    if (members && !buffer.empty())
    {
        members->fini_function(buffer.data());
    }
}

void GenericController::_create_runtime(const std::string& task_name, const TaskDef& task)
{
    auto runtime = std::make_unique<TaskRuntime>();

    runtime->introspection_library =
        rclcpp::get_typesupport_library(task.type, "rosidl_typesupport_introspection_cpp");
    const auto* introspection_ts = rclcpp::get_message_typesupport_handle(
        task.type, "rosidl_typesupport_introspection_cpp", *runtime->introspection_library);
    runtime->members = static_cast<const intro::MessageMembers*>(introspection_ts->data);

    runtime->cpp_library = rclcpp::get_typesupport_library(task.type, "rosidl_typesupport_cpp");
    const auto* cpp_ts = rclcpp::get_message_typesupport_handle(task.type, "rosidl_typesupport_cpp",
                                                                *runtime->cpp_library);
    runtime->serializer = std::make_unique<rclcpp::SerializationBase>(cpp_ts);

    const size_t words =
        (runtime->members->size_of_ + sizeof(std::max_align_t) - 1) / sizeof(std::max_align_t);
    runtime->buffer.resize(words);
    runtime->members->init_function(runtime->buffer.data(),
                                    rosidl_runtime_cpp::MessageInitialization::ALL);

    auto* base = reinterpret_cast<uint8_t*>(runtime->buffer.data());
    for (const auto& field : task.fields)
    {
        size_t offset = 0;
        const auto* member = _find_member(runtime->members, field.path, offset);
        if (!member)
        {
            throw std::runtime_error(task.type + " has no field " + field.path);
        }
        if (member->type_id_ != intro::ROS_TYPE_DOUBLE && member->type_id_ != intro::ROS_TYPE_FLOAT)
        {
            throw std::runtime_error(task.type + ": " + field.path +
                                     " is not a float or double field");
        }
        if (member->is_array_ && !field.index)
        {
            throw std::runtime_error(task.type + ": " + field.path + " is an array, give a list");
        }
        if (!member->is_array_ && field.index)
        {
            throw std::runtime_error(task.type + ": " + field.path + " is not an array");
        }
        if (!field.index)
        {
            continue;
        }
        const bool fixed = member->array_size_ > 0 && !member->is_upper_bound_;
        if (member->array_size_ > 0 && *field.index >= member->array_size_)
        {
            throw std::runtime_error(task.type + ": " + field.path + " holds at most " +
                                     std::to_string(member->array_size_));
        }
        if (!fixed && member->size_function(base + offset) <= *field.index)
        {
            member->resize_function(base + offset, *field.index + 1);
        }
    }
    for (const auto& field : task.fields)
    {
        size_t offset = 0;
        runtime->targets.push_back(_field_target(*runtime, field));
        runtime->types.push_back(_find_member(runtime->members, field.path, offset)->type_id_);
    }

    size_t stamp_offset = 0;
    const auto* stamp = _find_member(runtime->members, "header.stamp", stamp_offset);
    if (stamp && stamp->type_id_ == intro::ROS_TYPE_MESSAGE && !stamp->is_array_)
    {
        runtime->stamp_offset = stamp_offset;
    }

    runtime->publisher = create_generic_publisher(task.topic, task.type, rclcpp::QoS(10));
    runtime->timer = create_wall_timer(
        std::chrono::nanoseconds(static_cast<int64_t>(1e9 / task.frequency)),
        [this, task_name]()
        {
            if (!_joy_live(_tasks.at(task_name)))
            {
                _publish_task(task_name);
            }
        });

    _runtimes[task_name] = std::move(runtime);
}

void GenericController::_create_takeover(const TakeoverDef& takeover)
{
    _armed_publisher = create_publisher<std_msgs::msg::Bool>(
        ARMED_TOPIC, rclcpp::QoS(1).reliable().transient_local());
    _lock_publisher = create_publisher<std_msgs::msg::Bool>(takeover.lock_topic, 10);
    _set_mode(Mode::MANUAL);

    _arm_service = create_service<Trigger>(
        takeover.arm_service, std::bind(&GenericController::_arm_callback, this,
                                        std::placeholders::_1, std::placeholders::_2));
    _take_control_service = create_service<Trigger>(
        takeover.take_control_service, std::bind(&GenericController::_take_control_callback, this,
                                                 std::placeholders::_1, std::placeholders::_2));
    _safety_timer =
        create_wall_timer(SAFETY_INTERVAL, std::bind(&GenericController::_safety_callback, this));
}

void GenericController::_set_mode(Mode mode)
{
    _mode = mode;
    std_msgs::msg::Bool msg;
    msg.data = mode == Mode::AUTONOMY;
    _armed_publisher->publish(msg);
    msg.data = !msg.data;
    _lock_publisher->publish(msg);
}

void GenericController::_safety_callback()
{
    std_msgs::msg::Bool lock;
    lock.data = _mode != Mode::AUTONOMY;
    _lock_publisher->publish(lock);

    if (count_publishers(ARMED_TOPIC) > 1)
    {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                              "Another generic_controller is running: whichever is in manual "
                              "locks navigation out - stop one of them");
    }
}

void GenericController::_arm_callback(const std::shared_ptr<Trigger::Request> /*request*/,
                                      std::shared_ptr<Trigger::Response> response)
{
    if (_mode == Mode::AUTONOMY)
    {
        response->success = true;
        response->message = "already armed";
        return;
    }
    const bool joy_fresh =
        _last_joy && (now() - _last_joy_time) < rclcpp::Duration(JOY_STALE_TIME);
    if (joy_fresh && _held(_deadman))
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
    _set_mode(Mode::AUTONOMY);
    RCLCPP_INFO(get_logger(), "Autonomy armed");
    response->success = true;
    response->message = "autonomy armed: the gamepad is silent until the deadman is held";
}

void GenericController::_take_control_callback(
    const std::shared_ptr<Trigger::Request> /*request*/,
    std::shared_ptr<Trigger::Response> response)
{
    if (_mode == Mode::AUTONOMY)
    {
        RCLCPP_WARN(get_logger(), "Operator took control (console)");
        _set_mode(Mode::MANUAL);
        for (const auto& [name, task] : _tasks)
        {
            _runtimes.at(name)->stops_remaining = task.stop_burst;
            _publish_task(name);
        }
    }
    response->success = true;
    response->message = "manual: autonomy is locked out; the gamepad drives while the deadman is held";
}

void GenericController::_joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
{
    _last_joy = *msg;
    _last_joy_time = now();

    for (const auto& [name, task] : _tasks)
    {
        _publish_task(name);
    }
}

bool GenericController::_joy_live(const TaskDef& task) const
{
    return _last_joy && (now() - _last_joy_time).nanoseconds() < task.timeout_ns;
}

void GenericController::_publish_task(const std::string& task_name)
{
    const auto& task = _tasks.at(task_name);
    auto& runtime = *_runtimes.at(task_name);

    const bool held = _joy_live(task) && _held(_deadman);
    if (_mode == Mode::AUTONOMY)
    {
        if (!held)
        {
            return;
        }
        RCLCPP_WARN(get_logger(), "Operator took control (deadman)");
        _set_mode(Mode::MANUAL);
    }

    if (held)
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

    std::map<std::string, double> values;
    if (held)
    {
        for (const auto& [control, binding] : _bindings.at(task_name))
        {
            double scale = binding.scaling.at("default");
            for (const auto& enable : task.enables)
            {
                if (binding.scaling.contains(enable) && _held(_enables.at(enable)))
                {
                    scale = binding.scaling.at(enable);
                    break;
                }
            }
            values[control] = _read(binding) * scale;
        }
    }

    auto* base = reinterpret_cast<uint8_t*>(runtime.buffer.data());
    for (size_t i = 0; i < task.fields.size(); ++i)
    {
        const double value = held ? values.at(task.fields[i].control) : 0.0;
        if (runtime.types[i] == intro::ROS_TYPE_FLOAT)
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
        *reinterpret_cast<builtin_interfaces::msg::Time*>(base + *runtime.stamp_offset) = now();
    }

    rclcpp::SerializedMessage serialized;
    runtime.serializer->serialize_message(base, &serialized);
    runtime.publisher->publish(serialized);
}

double GenericController::_read(const BindingDef& binding) const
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

bool GenericController::_held(const BindingDef& binding) const
{
    return _read(binding) >= binding.threshold;
}

uint8_t* GenericController::_field_target(TaskRuntime& runtime, const FieldDef& field)
{
    size_t offset = 0;
    const auto* member = _find_member(runtime.members, field.path, offset);
    auto* target = reinterpret_cast<uint8_t*>(runtime.buffer.data()) + offset;
    if (!field.index)
    {
        return target;
    }
    return static_cast<uint8_t*>(member->get_function(target, *field.index));
}

const intro::MessageMember* GenericController::_find_member(const intro::MessageMembers* members,
                                                            const std::string& path,
                                                            size_t& offset)
{
    offset = 0;
    size_t start = 0;
    while (true)
    {
        const size_t dot = path.find('.', start);
        const std::string name =
            path.substr(start, dot == std::string::npos ? std::string::npos : dot - start);

        const intro::MessageMember* member = nullptr;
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
        if (member->type_id_ != intro::ROS_TYPE_MESSAGE || member->is_array_)
        {
            return nullptr;
        }
        members = static_cast<const intro::MessageMembers*>(member->members_->data);
        start = dot + 1;
    }
}

GenericController::TaskDef GenericController::_parse_task(const std::string& task)
{
    const std::string t = "task." + task + ".";
    TaskDef d;
    d.type = get_parameter(t + "interface_type").as_string();
    d.topic = get_parameter(t + "topic").as_string();
    get_parameter(t + "frequency", d.frequency);
    get_parameter(t + "timeout_ns", d.timeout_ns);
    get_parameter(t + "stop_burst", d.stop_burst);

    if (!_children(t + "takeover").empty())
    {
        const std::string k = t + "takeover.";
        d.takeover = TakeoverDef{get_parameter(k + "lock_topic").as_string(),
                                 get_parameter(k + "arm_service").as_string(),
                                 get_parameter(k + "take_control_service").as_string()};
    }

    std::vector<std::string> enables;
    if (get_parameter(t + "enables", enables))
    {
        d.enables.insert(enables.begin(), enables.end());
    }

    _parse_message(t + "message", "", d);
    return d;
}

void GenericController::_parse_message(const std::string& param, const std::string& path,
                                       TaskDef& task)
{
    if (has_parameter(param))
    {
        const auto p = get_parameter(param);
        if (p.get_type() == ParameterType::PARAMETER_STRING_ARRAY)
        {
            const auto controls = p.as_string_array();
            for (size_t i = 0; i < controls.size(); ++i)
            {
                task.fields.push_back({path, i, controls[i]});
            }
        }
        else
        {
            task.fields.push_back({path, std::nullopt, p.as_string()});
        }
        return;
    }
    for (const auto& key : _children(param))
    {
        _parse_message(param + "." + key, path.empty() ? key : path + "." + key, task);
    }
}

void GenericController::_bind_task(const std::string& task_name, const TaskDef& task)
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
        if (!bindings.contains(field.control))
        {
            bindings[field.control] = _parse_binding("device." + task_name + "." + field.control);
            if (!bindings[field.control].scaling.contains("default"))
            {
                throw std::runtime_error("device." + task_name + "." + field.control +
                                         " needs scaling.default");
            }
        }
    }
}

GenericController::BindingDef GenericController::_parse_binding(const std::string& param)
{
    const std::string k = param + ".";
    if (_children(param).empty())
    {
        throw std::runtime_error(_device_name + " does not bind " + param);
    }

    BindingDef d;
    int64_t index;
    if (get_parameter(k + "axis", index))
    {
        d.axis = index;
    }
    if (get_parameter(k + "button", index))
    {
        d.button = index;
    }
    double value;
    if (get_parameter(k + "rest", value))
    {
        d.rest = value;
    }
    if (get_parameter(k + "pressed", value))
    {
        d.pressed = value;
    }
    get_parameter(k + "deadband", d.deadband);
    get_parameter(k + "invert", d.invert);
    get_parameter(k + "threshold", d.threshold);
    get_parameters(k + "scaling", d.scaling);

    if (!d.axis && !d.button)
    {
        throw std::runtime_error(param + " needs axis or button");
    }
    return d;
}

std::vector<std::string> GenericController::_children(const std::string& prefix) const
{
    std::set<std::string> keys;
    const std::string p = prefix + ".";
    for (const auto& name : list_parameters({prefix}, 0).names)
    {
        if (name.rfind(p, 0) != 0)
        {
            continue;
        }
        const auto rest = name.substr(p.size());
        keys.insert(rest.substr(0, rest.find('.')));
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
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Error running generic controller: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
