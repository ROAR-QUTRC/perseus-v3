#pragma once

/**
 * @file runtime_message.hpp
 * @brief A ROS message or service request whose type is only known at runtime.
 */

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/time.hpp>
#include <rcpputils/shared_library.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>
#include <string>
#include <vector>

#include "generic_controller/controller_config.hpp"

enum class interface_kind
{
    MESSAGE,
    SERVICE_REQUEST,
};

/**
 * @brief Loads a type by name and writes the configured fields into one instance of it.
 *
 * ROS describes every type with introspection data: each field's name, type and byte offset.
 * That is used once, in the constructor, to turn field paths such as twist.linear.x into memory
 * addresses. Writing a value afterwards is a plain copy to that address.
 */
class RuntimeMessage
{
public:
    /**
     * @throws std::runtime_error if the type or a field doesn't exist, or a field has the wrong type.
     */
    RuntimeMessage(const std::string& type, interface_kind kind,
                   const std::vector<controller_config::field_t>& fields);

    /**
     * @brief Writes one value per field. Also sets header.stamp if there is one.
     * @param values In the same order as the fields given to the constructor.
     * @throws std::invalid_argument if there isn't exactly one value per field.
     */
    void write(const rclcpp::Time& stamp, const std::vector<double>& values);

    /** @throws std::logic_error if this is a service request. */
    rclcpp::SerializedMessage serialize() const;

    void* get_data();

private:
    using message_members_t = rosidl_typesupport_introspection_cpp::MessageMembers;
    using message_member_t = rosidl_typesupport_introspection_cpp::MessageMember;

    /** @brief Owns the memory of one message, built and destroyed by its typesupport. */
    class MessageBuffer
    {
    public:
        explicit MessageBuffer(const message_members_t* members);
        ~MessageBuffer();
        MessageBuffer(const MessageBuffer&) = delete;
        MessageBuffer& operator=(const MessageBuffer&) = delete;

        uint8_t* get_data();
        const uint8_t* get_data() const;

    private:
        const message_members_t* _members;
        std::vector<std::max_align_t> _storage;
    };

    /** @brief A configured field and where its value goes. */
    struct target_t
    {
        controller_config::field_t field;
        const message_member_t* member;
        uint8_t* address;
    };

    void _load_message(const std::string& type);
    void _load_service_request(const std::string& type);
    void _add_target(const std::string& type, const controller_config::field_t& field);
    void _find_stamp();

    // The libraries have to be declared first: the buffer and serializer use code inside them, and
    // members are destroyed in reverse order.
    std::shared_ptr<rcpputils::SharedLibrary> _introspection_library;
    std::shared_ptr<rcpputils::SharedLibrary> _serialization_library;
    const message_members_t* _members = nullptr;
    std::unique_ptr<rclcpp::SerializationBase> _serializer;
    std::unique_ptr<MessageBuffer> _buffer;
    std::vector<target_t> _targets;
    std::optional<size_t> _stamp_offset;
};
