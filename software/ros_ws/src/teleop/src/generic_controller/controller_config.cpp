#include "generic_controller/controller_config.hpp"

#include <cmath>
#include <stdexcept>

namespace controller_config
{
    /** @brief The parameters under one YAML entry, with the path kept for error messages. */
    struct group_t
    {
        std::string path;
        parameters_t values;
    };

    static const std::set<std::string> SOURCE_KEYS = {"axis", "button", "rest", "pressed"};
    static const std::set<std::string> ENABLE_KEYS = {
        "axis", "button", "rest", "pressed", "deadband", "invert", "priority", "dependent",
        "condition.comparison", "condition.threshold", "condition.tolerance"};
    static const std::set<std::string> INPUT_KEYS = {"axis", "button", "rest", "pressed",
                                                     "deadband", "invert", "deadman"};
    static const std::set<std::string> TASK_KEYS = {"interface_type", "topic", "service", "trigger",
                                                    "deadman", "frequency", "timeout_ns", "stop_burst"};

    static void require(bool is_valid, const std::string& error)
    {
        if (!is_valid)
        {
            throw std::runtime_error(error);
        }
    }

    static group_t select_group(const parameters_t& parameters, const std::string& path)
    {
        const std::string prefix = path + ".";
        group_t group{path, {}};
        for (const auto& [name, value] : parameters)
        {
            if (name.starts_with(prefix))
            {
                group.values.emplace(name.substr(prefix.size()), value);
            }
        }
        return group;
    }

    static std::set<std::string> get_child_names(const group_t& group)
    {
        std::set<std::string> names;
        for (const auto& [key, value] : group.values)
        {
            names.insert(key.substr(0, key.find('.')));
        }
        return names;
    }

    static void check_keys(const group_t& group, const std::set<std::string>& allowed_keys,
                           const std::optional<std::string>& allowed_prefix = std::nullopt)
    {
        for (const auto& [key, value] : group.values)
        {
            const bool is_allowed =
                allowed_keys.contains(key) || (allowed_prefix && key.starts_with(*allowed_prefix));
            require(is_allowed, group.path + ": unknown key " + key);
        }
    }

    template <typename value_t>
    static std::optional<value_t> find_value(const group_t& group, const std::string& key)
    {
        const auto found = group.values.find(key);
        if (found == group.values.end())
        {
            return std::nullopt;
        }
        try
        {
            return found->second.get<value_t>();
        }
        catch (const rclcpp::ParameterTypeException& error)
        {
            throw std::runtime_error(group.path + "." + key + ": " + error.what());
        }
    }

    static std::vector<std::string> get_names(const group_t& group, const std::string& key)

    {
        const auto found = group.values.find(key);
        if (found != group.values.end() &&
            found->second.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY)
        {
            return found->second.get<std::vector<std::string>>();
        }
        const auto name = find_value<std::string>(group, key);
        return name ? std::vector<std::string>{*name} : std::vector<std::string>{};
    }

    static void require_enable(const pad_t& pad, const std::string& user, const std::string& name)
    {
        require(pad.enables.contains(name), user + ": " + pad.name + " has no device.enables." + name);
    }

    /**
     * @brief Reads one pad entry and fills in whatever it leaves out from the entries it follows.
     * @param path Entry under device, e.g. inputs.drive_forward.
     * @param visited Entries already being read, to catch entries that follow each other in a loop.
     */
    static group_t read_pad_entry(const group_t& device, const std::string& path,
                                  std::set<std::string> visited = {})
    {
        group_t entry = select_group(device.values, path);
        entry.path = device.path + "." + path;
        require(visited.insert(path).second, entry.path + " follows itself");
        require(!entry.values.empty(), "the pad has no " + entry.path);

        // Existing keys are never replaced, so the most specific follows has to be filled in first.
        for (const std::string section : {"condition.", "scaling.", ""})
        {
            const auto followed_path = find_value<std::string>(entry, section + "follows");
            if (!followed_path)
            {
                continue;
            }
            entry.values.erase(section + "follows");
            const group_t followed = read_pad_entry(device, *followed_path, visited);

            // A trigger's rest and pressed values make no sense for a button, and the other way round.
            const bool is_source_replaced =
                section.empty() &&
                ((entry.values.contains("axis") && followed.values.contains("button")) ||
                 (entry.values.contains("button") && followed.values.contains("axis")));
            for (const auto& [key, value] : followed.values)
            {
                if (!is_source_replaced || !SOURCE_KEYS.contains(key))
                {
                    entry.values.emplace(section + key, value);
                }
            }
        }
        return entry;
    }

    static source_t parse_source(const group_t& entry)
    {
        source_t source;
        source.axis = find_value<int64_t>(entry, "axis");
        source.button = find_value<int64_t>(entry, "button");
        source.rest = find_value<double>(entry, "rest");
        source.pressed = find_value<double>(entry, "pressed");
        source.deadband = find_value<double>(entry, "deadband").value_or(source.deadband);
        source.invert = find_value<bool>(entry, "invert").value_or(source.invert);

        require(source.axis.has_value() != source.button.has_value(),
                entry.path + " needs either axis or button");
        require(source.rest.has_value() == source.pressed.has_value(),
                entry.path + " needs both rest and pressed, or neither");
        require(!source.rest || *source.rest != *source.pressed,
                entry.path + ": rest and pressed can't be the same");
        return source;
    }

    static condition_t parse_condition(const group_t& entry)
    {
        static const std::map<std::string, comparison_direction> DIRECTIONS = {
            {"gt", comparison_direction::ABOVE}, {"lt", comparison_direction::BELOW}};
        static const std::map<std::string, comparison_equality> EQUALITIES = {
            {"eq", comparison_equality::EQUAL}, {"ne", comparison_equality::NOT_EQUAL}};

        condition_t condition;
        for (const auto& name : get_names(entry, "condition.comparison"))
        {
            const bool is_direction = DIRECTIONS.contains(name) && !condition.direction;
            const bool is_equality = EQUALITIES.contains(name) && !condition.equality;
            require(is_direction || is_equality,
                    entry.path + ".condition.comparison must be gt or lt, eq or ne, or one of each");
            if (is_direction)
            {
                condition.direction = DIRECTIONS.at(name);
            }
            else
            {
                condition.equality = EQUALITIES.at(name);
            }
        }
        if (!condition.direction && !condition.equality)
        {
            condition.direction = comparison_direction::ABOVE;
        }

        condition.threshold =
            find_value<double>(entry, "condition.threshold").value_or(condition.threshold);
        condition.tolerance =
            find_value<double>(entry, "condition.tolerance").value_or(condition.tolerance);
        require(condition.tolerance >= 0.0, entry.path + ".condition.tolerance can't be negative");
        return condition;
    }

    static enable_t parse_enable(const group_t& entry)
    {
        check_keys(entry, ENABLE_KEYS);
        enable_t enable;
        enable.source = parse_source(entry);
        enable.condition = parse_condition(entry);
        enable.priority = find_value<int64_t>(entry, "priority").value_or(enable.priority);
        enable.dependent = find_value<std::string>(entry, "dependent");
        return enable;
    }

    static void check_dependents(const pad_t& pad, const std::string& name)
    {
        const std::string path = "device.enables." + name + ".dependent";
        std::set<std::string> visited = {name};
        std::optional<std::string> dependent = pad.enables.at(name).dependent;
        while (dependent)
        {
            require_enable(pad, path, *dependent);
            require(visited.insert(*dependent).second, path + " loops");
            dependent = pad.enables.at(*dependent).dependent;
        }
    }

    static input_t parse_input(const pad_t& pad, const group_t& entry)
    {
        const std::string default_key = "default";
        check_keys(entry, INPUT_KEYS, "scaling.");
        input_t input;
        input.source = parse_source(entry);
        input.deadman = find_value<std::string>(entry, "deadman");
        if (input.deadman)
        {
            require_enable(pad, entry.path + ".deadman", *input.deadman);
        }

        group_t scaling = select_group(entry.values, "scaling");
        scaling.path = entry.path + ".scaling";
        require(scaling.values.contains(default_key), scaling.path + " needs " + default_key);
        input.default_scale = *find_value<double>(scaling, default_key);
        scaling.values.erase(default_key);

        std::set<int64_t> priorities;
        for (const auto& [enable_name, value] : scaling.values)
        {
            require_enable(pad, scaling.path, enable_name);
            require(priorities.insert(pad.enables.at(enable_name).priority).second,
                    scaling.path + ": " + enable_name + " has the same priority as another enable");
            input.enable_scales[enable_name] = *find_value<double>(scaling, enable_name);
        }
        return input;
    }

    static pad_t parse_pad(const group_t& device)
    {
        pad_t pad;
        pad.name = find_value<std::string>(device, "name").value_or(pad.name);
        for (const auto& name : get_child_names(select_group(device.values, "enables")))
        {
            pad.enables[name] = parse_enable(read_pad_entry(device, "enables." + name));
        }
        for (const auto& [name, enable] : pad.enables)
        {
            check_dependents(pad, name);
        }
        for (const auto& name : get_child_names(select_group(device.values, "inputs")))
        {
            require(!pad.enables.contains(name), name + " is both an enable and an input");
            pad.inputs[name] = parse_input(pad, read_pad_entry(device, "inputs." + name));
        }
        return pad;
    }

    static std::vector<field_t> parse_fields(const pad_t& pad, const group_t& task,
                                             const std::optional<std::string>& task_deadman)
    {
        group_t message = select_group(task.values, "message");
        message.path = task.path + ".message";
        std::vector<field_t> fields;
        for (const auto& [path, value] : message.values)
        {
            const bool is_list = value.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY;
            const std::vector<std::string> names = get_names(message, path);
            for (size_t i = 0; i < names.size(); ++i)
            {
                field_t field{path, std::nullopt, names[i], pad.enables.contains(names[i]), task_deadman};
                if (is_list)
                {
                    field.index = i;
                }
                if (!field.is_enable)
                {
                    require(pad.inputs.contains(field.name), message.path + ": " + pad.name +
                                                                 " has no input or enable called " +
                                                                 field.name);
                    const auto& input_deadman = pad.inputs.at(field.name).deadman;
                    field.deadman = input_deadman ? input_deadman : task_deadman;
                }
                fields.push_back(field);
            }
        }
        return fields;
    }

    static topic_task_t parse_topic_task(const pad_t& pad, const group_t& group)
    {
        require(!group.values.contains("trigger"), group.path + ".trigger only works with service");
        const auto deadman = find_value<std::string>(group, "deadman");

        topic_task_t task;
        task.type = *find_value<std::string>(group, "interface_type");
        task.topic = *find_value<std::string>(group, "topic");
        task.fields = parse_fields(pad, group, deadman);
        task.frequency = find_value<double>(group, "frequency").value_or(task.frequency);
        task.timeout_ns = find_value<int64_t>(group, "timeout_ns").value_or(task.timeout_ns);
        task.stop_burst = find_value<int64_t>(group, "stop_burst").value_or(task.stop_burst);
        require(std::isfinite(task.frequency) && task.frequency > 0.0,
                group.path + ".frequency must be above 0");
        require(task.timeout_ns > 0, group.path + ".timeout_ns must be above 0");
        require(task.stop_burst > 0, group.path + ".stop_burst must be above 0");

        if (deadman)
        {
            require_enable(pad, group.path + ".deadman", *deadman);
            task.publish_deadmans.insert(*deadman);
        }
        for (const auto& field : task.fields)
        {
            require(field.deadman.has_value(), group.path + ": " + field.name + " has no deadman");
            task.publish_deadmans.insert(*field.deadman);
        }
        require(!task.publish_deadmans.empty(), group.path + " has no deadman");
        return task;
    }

    static service_task_t parse_service_task(const pad_t& pad, const group_t& group)
    {
        service_task_t task;
        task.type = *find_value<std::string>(group, "interface_type");
        task.service = *find_value<std::string>(group, "service");
        task.trigger = find_value<std::string>(group, "trigger").value_or("");
        task.deadman = find_value<std::string>(group, "deadman");
        require_enable(pad, group.path + ".trigger", task.trigger);
        if (task.deadman)
        {
            require_enable(pad, group.path + ".deadman", *task.deadman);
        }
        task.fields = parse_fields(pad, group, task.deadman);
        return task;
    }

    config_t load(const parameters_t& parameters)
    {
        config_t config;
        config.pad = parse_pad(select_group(parameters, "device"));

        const group_t tasks = select_group(parameters, "task");
        require(!tasks.values.empty(), "no task.* parameters: pass an output file");
        for (const auto& name : get_child_names(tasks))
        {
            const group_t group = select_group(parameters, "task." + name);
            check_keys(group, TASK_KEYS, "message.");
            require(group.values.contains("interface_type"), group.path + " needs interface_type");
            const bool has_topic = group.values.contains("topic");
            const bool has_service = group.values.contains("service");
            require(has_topic != has_service, group.path + " needs either topic or service");
            if (has_topic)
            {
                config.topic_tasks[name] = parse_topic_task(config.pad, group);
            }
            else
            {
                config.service_tasks[name] = parse_service_task(config.pad, group);
            }
        }
        return config;
    }
}
