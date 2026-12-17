// Copyright 2024 Open Source Robotics Foundation, Inc.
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

#ifndef DETAIL__EVENT_HPP_
#define DETAIL__EVENT_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "rmw/event.h"
#include "rmw/event_callback_type.h"

#include "rmw_wait_set_data.hpp"

namespace rmw_zenoh_cpp
{
///=============================================================================
// A struct that represents an event status in rmw_zenoh.
enum rmw_zenoh_event_type_t
{
  // sentinel value
  ZENOH_EVENT_INVALID,

  // subscription events
  ZENOH_EVENT_REQUESTED_QOS_INCOMPATIBLE,
  ZENOH_EVENT_MESSAGE_LOST,
  ZENOH_EVENT_SUBSCRIPTION_INCOMPATIBLE_TYPE,
  ZENOH_EVENT_SUBSCRIPTION_MATCHED,
  ZENOH_EVENT_LIVELINESS_CHANGED,
  ZENOH_EVENT_REQUESTED_DEADLINE_MISSED,

  // publisher events
  ZENOH_EVENT_LIVELINESS_LOST,
  ZENOH_EVENT_OFFERED_DEADLINE_MISSED,
  ZENOH_EVENT_OFFERED_QOS_INCOMPATIBLE,
  ZENOH_EVENT_PUBLISHER_INCOMPATIBLE_TYPE,
  ZENOH_EVENT_PUBLICATION_MATCHED,
};

/// Helper value to indicate the maximum index of events supported.
#define ZENOH_EVENT_ID_MAX rmw_zenoh_event_type_t::ZENOH_EVENT_PUBLICATION_MATCHED

inline rmw_zenoh_event_type_t zenoh_event_from_rmw_event(
  rmw_event_type_t rmw_event_type) noexcept
{
  switch (rmw_event_type) {
    case RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE:
      return ZENOH_EVENT_REQUESTED_QOS_INCOMPATIBLE;
    case RMW_EVENT_OFFERED_QOS_INCOMPATIBLE:
      return ZENOH_EVENT_OFFERED_QOS_INCOMPATIBLE;
    case RMW_EVENT_MESSAGE_LOST:
      return ZENOH_EVENT_MESSAGE_LOST;
    case RMW_EVENT_LIVELINESS_CHANGED:
      return ZENOH_EVENT_LIVELINESS_CHANGED;
    case RMW_EVENT_LIVELINESS_LOST:
      return ZENOH_EVENT_LIVELINESS_LOST;
    case RMW_EVENT_REQUESTED_DEADLINE_MISSED:
      return ZENOH_EVENT_REQUESTED_DEADLINE_MISSED;
    case RMW_EVENT_OFFERED_DEADLINE_MISSED:
      return ZENOH_EVENT_OFFERED_DEADLINE_MISSED;
    default:
      return ZENOH_EVENT_INVALID;
  }
}

///=============================================================================
/// A struct to store status changes which can be mapped to rmw event statuses.
struct rmw_zenoh_event_status_t
{
  size_t total_count;
  size_t total_count_change;
  size_t current_count;
  int32_t current_count_change;
  // The data field can be used to store serialized information for more complex statuses.
  std::string data;
  // A boolean field to indicate if the status changed since the last take.
  bool changed;

  // Constructor.
  rmw_zenoh_event_status_t();
};

///=============================================================================
/// A class that manages callbacks that should be triggered when a new
/// message/request/response is received by an entity.
class DataCallbackManager
{
public:
  /// @brief Set the user defined callback that should be called when
  /// a new message/response/request is received.
  /// @param user_data the data that should be passed to the callback.
  /// @param callback the callback to be set.
  void set_callback(const void * user_data, rmw_event_callback_t callback);

  /// Trigger the user callback (inlined fast path when no callback is registered).
  inline void trigger_callback()
  {
    if (!has_callback_.load(std::memory_order_acquire)) {
      unread_count_.fetch_add(1, std::memory_order_seq_cst);
      if (!has_callback_.load(std::memory_order_seq_cst)) {
        return;
      }
      trigger_callback_pending_slow();
      return;
    }
    trigger_callback_active_slow();
  }

private:
  void trigger_callback_pending_slow();
  void trigger_callback_active_slow();

  std::mutex event_mutex_;
  /// User callback that can be set via set_callback().
  rmw_event_callback_t callback_ {nullptr};
  /// User data that should be passed to the user callback.
  const void * user_data_ {nullptr};
  /// Fast-path flag indicating whether callback_ is non-null.
  std::atomic<bool> has_callback_ {false};
  /// number of trigger requests made before the callback was set.
  std::atomic<size_t> unread_count_ {0};
};

/// A class to manage QoS related events.
class EventsManager
{
public:
  static_assert(ZENOH_EVENT_ID_MAX < 32, "changed_mask_ must hold all event IDs");

  /// @brief  Set the callback to be triggered when the relevant event is triggered.
  /// @param event_id the id of the event
  /// @param callback the callback to trigger for this event.
  /// @param user_data the data to be passed to the callback.
  void event_set_callback(
    rmw_zenoh_event_type_t event_id,
    rmw_event_callback_t callback,
    const void * user_data);

  /// @brief Get the status for an event.
  /// @param event_id the id for the event whose status should be retrieved.
  rmw_zenoh_event_status_t take_event_status(rmw_zenoh_event_type_t event_id);

  /// @brief Update the status for an event.
  /// @param event_id the id for the event whose status should be changed.
  /// @param current_count_change the change in the current count.
  void update_event_status(
    rmw_zenoh_event_type_t event_id,
    int32_t current_count_change);

  /// @brief Lock-free check whether an event has unread changes.
  bool has_event(rmw_zenoh_event_type_t event_id) const noexcept
  {
    return event_id <= ZENOH_EVENT_ID_MAX &&
           (changed_mask_.load(std::memory_order_acquire) & (uint32_t{1} << event_id)) != 0;
  }

  /// @brief Attach the condition variable provided by rmw_wait.
  /// @param wait_set_data to attach.
  bool queue_has_data_and_attach_condition_if_not(
    rmw_zenoh_event_type_t event_id,
    rmw_wait_set_data_t * wait_set_data);

  /// @brief Detach the condition variable provided by rmw_wait.
  bool detach_condition_and_event_queue_is_empty(
    rmw_zenoh_event_type_t event_id,
    rmw_wait_set_data_t * wait_set_data);

private:
  /// Single mutex protecting event statuses, callbacks, and attached wait sets
  /// so status updates and wait-set attach/detach cannot race.
  mutable std::mutex event_mutex_;
  /// Bitmask mirroring event_statuses_[id].changed for lock-free rmw_wait pre-scans.
  std::atomic<uint32_t> changed_mask_{0};
  /// Condition variables to attach for event notifications.
  WaitSetDataSet wait_set_data_[ZENOH_EVENT_ID_MAX + 1];

  rmw_event_callback_t event_callback_[ZENOH_EVENT_ID_MAX + 1] {nullptr};
  const void * event_data_[ZENOH_EVENT_ID_MAX + 1] {nullptr};
  size_t event_unread_count_[ZENOH_EVENT_ID_MAX + 1] {0};
  // Statuses for events supported.
  rmw_zenoh_event_status_t event_statuses_[ZENOH_EVENT_ID_MAX + 1];
};
}  // namespace rmw_zenoh_cpp

#endif  // DETAIL__EVENT_HPP_
