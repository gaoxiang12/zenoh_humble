// Copyright 2016-2018 Proyectos y Sistemas de Mantenimiento SL (eProsima).
// Copyright 2023 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// This file is originally from:
// https://github.com/ros2/rmw_fastrtps/blob/469624e3d483290d6f88fe4b89ee5feaa7694e61/rmw_fastrtps_cpp/src/type_support_common.hpp

#include <cassert>
#include <exception>
#include <functional>
#include <memory>

#include "rmw/error_handling.h"

#include "type_support.hpp"

namespace rmw_zenoh_cpp
{
///=============================================================================
TypeSupport::TypeSupport()
: max_size_bound_(false), is_plain_(false), members_(nullptr), has_data_(false),
  type_size_(0), exact_plain_data_size_(0), exact_plain_cdr_size_(0) {}

TypeSupport::TypeSupport(const message_type_support_callbacks_t * members)
: max_size_bound_(false), is_plain_(false), members_(nullptr), has_data_(false),
  type_size_(0), exact_plain_data_size_(0), exact_plain_cdr_size_(0)
{
  set_members(members);
}

void TypeSupport::set_name(const char * name)
{
  topic_data_type_name_ = std::string(name);
}

void TypeSupport::set_members(const message_type_support_callbacks_t * members)
{
  members_ = members;

#ifdef ROSIDL_TYPESUPPORT_FASTRTPS_HAS_PLAIN_TYPES
  char bounds_info;
  auto data_size = static_cast<uint32_t>(members->max_serialized_size(bounds_info));
  max_size_bound_ = 0 != (bounds_info & ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE);
  is_plain_ = bounds_info == ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE;
#else
  is_plain_ = true;
  auto data_size = static_cast<uint32_t>(members->max_serialized_size(is_plain_));
  max_size_bound_ = is_plain_;
#endif

  // A plain message of size 0 is an empty message
  if (is_plain_ && (data_size == 0) ) {
    has_data_ = false;
    ++data_size;  // Dummy byte
  } else {
    has_data_ = true;
  }

  // Total size is encapsulation size + data size
  exact_plain_data_size_ = data_size;
  exact_plain_cdr_size_ = 4 + data_size;
  type_size_ = exact_plain_cdr_size_;
  // Account for RTPS submessage alignment
  type_size_ = (type_size_ + 3) & ~3;
}

///=============================================================================
size_t TypeSupport::get_estimated_serialized_size(const void * ros_message, const void * impl) const
{
  if (is_plain_) {
    return exact_plain_cdr_size_;
  }

  assert(ros_message);
  assert(impl);

  auto callbacks = static_cast<const message_type_support_callbacks_t *>(impl);

  // Encapsulation size + message size
  return 4 + callbacks->get_serialized_size(ros_message);
}

///=============================================================================
size_t TypeSupport::get_exact_serialized_size(const void * ros_message, const void * impl) const
{
  if (!has_data_) {
    return 5;
  }
  if (is_plain_) {
    return exact_plain_cdr_size_;
  }

  assert(ros_message);
  assert(impl);

  auto callbacks = static_cast<const message_type_support_callbacks_t *>(impl);
  return 4 + callbacks->get_serialized_size(ros_message);
}

///=============================================================================
bool TypeSupport::serialize_ros_message(
  const void * ros_message,
  eprosima::fastcdr::Cdr & ser,
  const void * impl) const
{
  assert(ros_message);
  assert(impl);

  // Serialize encapsulation
  ser.serialize_encapsulation();

  // If type is not empty, serialize message
  if (has_data_) {
    auto callbacks = static_cast<const message_type_support_callbacks_t *>(impl);
    return callbacks->cdr_serialize(ros_message, ser);
  }

  // Otherwise, add a dummy byte
  ser << (uint8_t)0;
  return true;
}

///=============================================================================
bool TypeSupport::deserialize_ros_message(
  eprosima::fastcdr::Cdr & deser,
  void * ros_message,
  const void * impl) const
{
  assert(ros_message);
  assert(impl);

  try {
    // Deserialize encapsulation.
    deser.read_encapsulation();

    // If type is not empty, deserialize message
    if (has_data_) {
      auto callbacks = static_cast<const message_type_support_callbacks_t *>(impl);
      return callbacks->cdr_deserialize(deser, ros_message);
    }

    // Otherwise, consume dummy byte
    uint8_t dump = 0;
    deser >> dump;
    (void)dump;
  } catch (const eprosima::fastcdr::exception::Exception & e) {
    const char * type_name = topic_data_type_name_.empty() ?
      (members_ && members_->message_name_ ? members_->message_name_ : "") :
      get_name();
    RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
      "Fast CDR exception deserializing message of type %s. %s",
      type_name, e.what());
    return false;
  } catch (const std::exception & e) {
    const char * type_name = topic_data_type_name_.empty() ?
      (members_ && members_->message_name_ ? members_->message_name_ : "") :
      get_name();
    RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
      "Exception deserializing message of type %s. %s",
      type_name, e.what());
    return false;
  }

  return true;
}
}  // namespace rmw_zenoh_cpp
