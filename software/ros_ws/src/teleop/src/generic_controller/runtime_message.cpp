#include "generic_controller/runtime_message.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <cstring>
#include <rclcpp/typesupport_helpers.hpp>
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <rosidl_typesupport_introspection_cpp/field_types.hpp>
#include <rosidl_typesupport_introspection_cpp/identifier.hpp>
#include <rosidl_typesupport_introspection_cpp/service_introspection.hpp>
#include <stdexcept>

namespace introspection = rosidl_typesupport_introspection_cpp;
using controller_config::field_t;

static constexpr const char* SERIALIZATION_TYPESUPPORT = "rosidl_typesupport_cpp";

/** @brief A member and its offset from the start of the whole message. */
struct located_member_t
{
    const introspection::MessageMember* member;
    size_t offset;
};

static const introspection::MessageMember* find_member(const introspection::MessageMembers& members,
                                                       const std::string& name)
{
    for (uint32_t i = 0; i < members.member_count_; ++i)
    {
        if (name == members.members_[i].name_)
        {
            return &members.members_[i];
        }
    }
    return nullptr;
}

/** @brief Follows a dotted path such as twist.linear.x through nested messages. */
static std::optional<located_member_t> find_path(const introspection::MessageMembers& members,
                                                 const std::string& path)
{
    const size_t dot = path.find('.');
    const auto* member = find_member(members, path.substr(0, dot));
    if (!member)
    {
        return std::nullopt;
    }
    if (dot == std::string::npos)
    {
        return located_member_t{member, member->offset_};
    }
    if (member->type_id_ != introspection::ROS_TYPE_MESSAGE || member->is_array_)
    {
        return std::nullopt;
    }

    const auto* nested = static_cast<const introspection::MessageMembers*>(member->members_->data);
    auto located = find_path(*nested, path.substr(dot + 1));
    if (located)
    {
        located->offset += member->offset_;
    }
    return located;
}

static void check_field(const introspection::MessageMember& member, const std::string& type,
                        const field_t& field)
{
    const std::string description = type + ": " + field.path;
    const bool is_bool = member.type_id_ == introspection::ROS_TYPE_BOOLEAN;
    const bool is_number = member.type_id_ == introspection::ROS_TYPE_DOUBLE ||
                           member.type_id_ == introspection::ROS_TYPE_FLOAT;
    if (field.is_enable && !is_bool)
    {
        throw std::runtime_error(description + " is not a bool field, enable " + field.name +
                                 " can't fill it");
    }
    if (!field.is_enable && !is_number)
    {
        throw std::runtime_error(description + " is not a float or double field, input " +
                                 field.name + " can't fill it");
    }
    if (member.is_array_ && !field.index)
    {
        throw std::runtime_error(description + " is an array, give a list");
    }
    if (!member.is_array_ && field.index)
    {
        throw std::runtime_error(description + " is not an array");
    }
    if (field.index && member.array_size_ > 0 && *field.index >= member.array_size_)
    {
        throw std::runtime_error(description + " holds at most " + std::to_string(member.array_size_));
    }
}

template <typename value_t>
static void write_value(const introspection::MessageMember& member, uint8_t* address,
                        const std::optional<size_t>& index, value_t value)
{
    if (index)
    {
        member.assign_function(address, *index, &value);
    }
    else
    {
        std::memcpy(address, &value, sizeof(value));
    }
}

RuntimeMessage::RuntimeMessage(const std::string& type, interface_kind kind,
                               const std::vector<field_t>& fields)
{
    if (kind == interface_kind::MESSAGE)
    {
        _load_message(type);
    }
    else
    {
        _load_service_request(type);
    }
    _buffer = std::make_unique<MessageBuffer>(_members);

    for (const auto& field : fields)
    {
        _add_target(type, field);
    }
    _find_stamp();
}

void RuntimeMessage::write(const rclcpp::Time& stamp, const std::vector<double>& values)
{
    if (values.size() != _targets.size())
    {
        throw std::invalid_argument("expected " + std::to_string(_targets.size()) + " values, got " +
                                    std::to_string(values.size()));
    }
    for (size_t i = 0; i < _targets.size(); ++i)
    {
        const auto& [field, member, address] = _targets[i];
        const double value = values[i];
        switch (member->type_id_)
        {
        case introspection::ROS_TYPE_BOOLEAN:
            write_value(*member, address, field.index, value != 0.0);
            break;
        case introspection::ROS_TYPE_FLOAT:
            write_value(*member, address, field.index, static_cast<float>(value));
            break;
        default:
            write_value(*member, address, field.index, value);
            break;
        }
    }
    if (_stamp_offset)
    {
        *reinterpret_cast<builtin_interfaces::msg::Time*>(_buffer->get_data() + *_stamp_offset) = stamp;
    }
}

rclcpp::SerializedMessage RuntimeMessage::serialize() const
{
    if (!_serializer)
    {
        throw std::logic_error("service requests are sent unserialized");
    }
    rclcpp::SerializedMessage serialized;
    const MessageBuffer& buffer = *_buffer;
    _serializer->serialize_message(buffer.get_data(), &serialized);
    return serialized;
}

void* RuntimeMessage::get_data()
{
    return _buffer->get_data();
}

void RuntimeMessage::_load_message(const std::string& type)
{
    _introspection_library =
        rclcpp::get_typesupport_library(type, introspection::typesupport_identifier);
    const auto* introspection_typesupport = rclcpp::get_message_typesupport_handle(
        type, introspection::typesupport_identifier, *_introspection_library);
    _members = static_cast<const message_members_t*>(introspection_typesupport->data);

    _serialization_library = rclcpp::get_typesupport_library(type, SERIALIZATION_TYPESUPPORT);
    const auto* serialization_typesupport = rclcpp::get_message_typesupport_handle(
        type, SERIALIZATION_TYPESUPPORT, *_serialization_library);
    _serializer = std::make_unique<rclcpp::SerializationBase>(serialization_typesupport);
}

void RuntimeMessage::_load_service_request(const std::string& type)
{
    _introspection_library =
        rclcpp::get_typesupport_library(type, introspection::typesupport_identifier);
    const auto* typesupport = rclcpp::get_service_typesupport_handle(
        type, introspection::typesupport_identifier, *_introspection_library);
    _members =
        static_cast<const introspection::ServiceMembers*>(typesupport->data)->request_members_;
}

void RuntimeMessage::_add_target(const std::string& type, const field_t& field)
{
    const auto located = find_path(*_members, field.path);
    if (!located)
    {
        throw std::runtime_error(type + " has no field " + field.path);
    }
    const message_member_t& member = *located->member;
    check_field(member, type, field);

    uint8_t* const address = _buffer->get_data() + located->offset;
    const bool is_fixed_size = member.array_size_ > 0 && !member.is_upper_bound_;
    if (field.index && !is_fixed_size && member.size_function(address) <= *field.index)
    {
        member.resize_function(address, *field.index + 1);
    }
    _targets.push_back({field, &member, address});
}

void RuntimeMessage::_find_stamp()
{
    const auto located = find_path(*_members, "header.stamp");
    if (located && located->member->type_id_ == introspection::ROS_TYPE_MESSAGE &&
        !located->member->is_array_)
    {
        _stamp_offset = located->offset;
    }
}

RuntimeMessage::MessageBuffer::MessageBuffer(const message_members_t* members)
    : _members(members),
      _storage((members->size_of_ + sizeof(std::max_align_t) - 1) / sizeof(std::max_align_t))
{
    _members->init_function(_storage.data(), rosidl_runtime_cpp::MessageInitialization::ALL);
}

RuntimeMessage::MessageBuffer::~MessageBuffer()
{
    _members->fini_function(_storage.data());
}

uint8_t* RuntimeMessage::MessageBuffer::get_data()
{
    return reinterpret_cast<uint8_t*>(_storage.data());
}

const uint8_t* RuntimeMessage::MessageBuffer::get_data() const
{
    return reinterpret_cast<const uint8_t*>(_storage.data());
}
