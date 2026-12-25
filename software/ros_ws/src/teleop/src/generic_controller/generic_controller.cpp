#include "generic_controller/generic_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <functional>

using controller_config::comparison_direction;
using controller_config::comparison_equality;
using controller_config::field_t;

static bool is_condition_met(const controller_config::condition_t& condition, double value)
{
    const bool is_equal = std::abs(value - condition.threshold) <= condition.tolerance;
    if (!condition.direction)
    {
        return is_equal == (condition.equality == comparison_equality::EQUAL);
    }

    const bool is_past = condition.direction == comparison_direction::ABOVE
                             ? value > condition.threshold - condition.tolerance
                             : value < condition.threshold + condition.tolerance;
    if (!condition.equality)
    {
        return is_past;
    }
    return condition.equality == comparison_equality::EQUAL ? is_past || is_equal
                                                            : is_past && !is_equal;
}

GenericController::GenericController(const rclcpp::NodeOptions& options)
    : rclcpp::Node("generic_controller", options),
      _config(controller_config::load(get_node_parameters_interface()->get_parameter_overrides())),
      _last_joy_time(0, 0, get_clock()->get_clock_type())
{
    RCLCPP_INFO(get_logger(), "Pad: %s", _config.pad.name.c_str());
    for (const auto& [name, task] : _config.topic_tasks)
    {
        _create_topic_output(name, task);
    }
    for (const auto& [name, task] : _config.service_tasks)
    {
        _create_service_output(name, task);
    }

    _joy_subscription = create_subscription<sensor_msgs::msg::Joy>(
        "joy", QUEUE_DEPTH, std::bind(&GenericController::_joy_callback, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "Generic controller initialized");
}

void GenericController::_create_topic_output(const std::string& name,
                                             const controller_config::topic_task_t& task)
{
    RCLCPP_INFO(get_logger(), "%s -> topic %s [%s]", name.c_str(), task.topic.c_str(), task.type.c_str());
    _log_fields(task.fields);

    topic_output_t& output = _topic_outputs[name];
    output.task = task;
    output.message = std::make_unique<RuntimeMessage>(task.type, interface_kind::MESSAGE, task.fields);
    output.publisher = create_generic_publisher(task.topic, task.type, rclcpp::QoS(QUEUE_DEPTH));

    // _joy_callback does the publishing. This only sends the stop burst once /joy has gone quiet.
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / task.frequency));
    output.timeout_timer = create_wall_timer(period,
                                             [this, &output]()
                                             {
                                                 if (!_is_joy_live(output))
                                                 {
                                                     _update_topic(output);
                                                 }
                                             });
}

void GenericController::_create_service_output(const std::string& name,
                                               const controller_config::service_task_t& task)
{
    RCLCPP_INFO(get_logger(), "%s -> service %s [%s] on %s", name.c_str(), task.service.c_str(),
                task.type.c_str(), task.trigger.c_str());
    _log_fields(task.fields);

    service_output_t& output = _service_outputs[name];
    output.task = task;
    output.request =
        std::make_unique<RuntimeMessage>(task.type, interface_kind::SERVICE_REQUEST, task.fields);
    output.client = create_generic_client(task.service, task.type);
}

void GenericController::_log_fields(const std::vector<field_t>& fields) const
{
    for (const auto& field : fields)
    {
        const std::string index = field.index ? "[" + std::to_string(*field.index) + "]" : "";
        RCLCPP_INFO(get_logger(), "  %s%s <- %s (deadman: %s)", field.path.c_str(), index.c_str(),
                    field.name.c_str(), field.deadman.value_or("none").c_str());
    }
}

void GenericController::_joy_callback(const sensor_msgs::msg::Joy::SharedPtr joy)
{
    _joy = *joy;
    _last_joy_time = now();

    for (auto& [name, output] : _topic_outputs)
    {
        _update_topic(output);
    }
    for (auto& [name, output] : _service_outputs)
    {
        _update_service(output);
    }
}

bool GenericController::_is_joy_live(const topic_output_t& output) const
{
    return (now() - _last_joy_time).nanoseconds() < output.task.timeout_ns;
}

void GenericController::_update_topic(topic_output_t& output)
{
    const auto& deadmans = output.task.publish_deadmans;
    const bool is_active = _is_joy_live(output) &&
                           std::any_of(deadmans.begin(), deadmans.end(),
                                       [this](const std::string& deadman)
                                       { return _is_held(deadman); });
    if (is_active)
    {
        output.stops_remaining = output.task.stop_burst;
    }
    else if (output.stops_remaining > 0)
    {
        --output.stops_remaining;
    }
    else
    {
        return;
    }

    std::vector<double> values(output.task.fields.size(), 0.0);
    if (is_active)
    {
        values = _get_values(output.task.fields);
    }
    output.message->write(now(), values);
    output.publisher->publish(output.message->serialize());
}

void GenericController::_update_service(service_output_t& output)
{
    const auto& task = output.task;
    const bool is_triggered = _is_held(task.trigger);
    const bool is_pressed = is_triggered && !output.was_triggered;
    output.was_triggered = is_triggered;
    if (!is_pressed || (task.deadman && !_is_held(*task.deadman)))
    {
        return;
    }
    if (!output.client->service_is_ready())
    {
        RCLCPP_WARN(get_logger(), "%s is not available, ignoring %s", task.service.c_str(),
                    task.trigger.c_str());
        return;
    }

    output.request->write(now(), _get_values(task.fields));
    // Responses aren't used, so drop earlier calls that never got one.
    output.client->prune_pending_requests();
    output.client->async_send_request(output.request->get_data());
    RCLCPP_INFO(get_logger(), "Called %s", task.service.c_str());
}

bool GenericController::_is_held(const std::string& enable_name) const
{
    const auto& enable = _config.pad.enables.at(enable_name);
    if (enable.dependent && !_is_held(*enable.dependent))
    {
        return false;
    }
    const std::optional<double> value = _read_source(enable.source);
    return value && is_condition_met(enable.condition, *value);
}

double GenericController::_get_value(const controller_config::field_t& field) const
{
    if (field.deadman && !_is_held(*field.deadman))
    {
        return 0.0;
    }
    if (field.is_enable)
    {
        return _is_held(field.name) ? 1.0 : 0.0;
    }
    const auto& input = _config.pad.inputs.at(field.name);
    return _read_source(input.source).value_or(0.0) * _get_scale(input);
}

std::vector<double> GenericController::_get_values(const std::vector<field_t>& fields) const
{
    std::vector<double> values;
    for (const auto& field : fields)
    {
        values.push_back(_get_value(field));
    }
    return values;
}

std::optional<double> GenericController::_read_source(const controller_config::source_t& source) const
{
    double value = 0.0;
    if (source.axis && static_cast<size_t>(*source.axis) < _joy.axes.size())
    {
        value = _joy.axes[*source.axis];
    }
    else if (source.button && static_cast<size_t>(*source.button) < _joy.buttons.size())
    {
        value = _joy.buttons[*source.button];
    }
    else
    {
        return std::nullopt;
    }

    if (!std::isfinite(value))
    {
        return std::nullopt;
    }
    if (source.rest && source.pressed)
    {
        value = (value - *source.rest) / (*source.pressed - *source.rest);
    }
    if (std::abs(value) < source.deadband)
    {
        value = 0.0;
    }
    return source.invert ? -value : value;
}

double GenericController::_get_scale(const controller_config::input_t& input) const
{
    double scale = input.default_scale;
    std::optional<int64_t> best_priority;
    for (const auto& [enable_name, enable_scale] : input.enable_scales)
    {
        const int64_t priority = _config.pad.enables.at(enable_name).priority;
        if (_is_held(enable_name) && (!best_priority || priority < *best_priority))
        {
            best_priority = priority;
            scale = enable_scale;
        }
    }
    return scale;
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
