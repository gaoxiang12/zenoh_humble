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

#include <algorithm>
#include <deque>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include "event.hpp"

#include "logging_macros.hpp"

#include "rmw/error_handling.h"

namespace rmw_zenoh_cpp
{
rmw_zenoh_event_type_t zenoh_event_from_rmw_event(rmw_event_type_t rmw_event_type)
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
rmw_zenoh_event_status_t::rmw_zenoh_event_status_t()
: total_count(0),
  total_count_change(0),
  current_count(0),
  current_count_change(0),
  data(std::string()),
  changed(false)
{
  // Do nothing.
}

///=============================================================================
void DataCallbackManager::set_callback(
  const void * user_data, rmw_event_callback_t callback)
{
  std::lock_guard<std::mutex> lock_mutex(event_mutex_);

  if (callback) {
    user_data_ = user_data;
    callback_ = callback;
    has_callback_.store(true, std::memory_order_seq_cst);
    // Push events arrived before setting the executor callback.
    const size_t pending = unread_count_.exchange(0, std::memory_order_seq_cst);
    if (pending > 0) {
      callback_(user_data_, pending);
    }
  } else {
    has_callback_.store(false, std::memory_order_seq_cst);
    user_data_ = nullptr;
    callback_ = nullptr;
  }
}

///=============================================================================
void DataCallbackManager::trigger_callback()
{
  if (!has_callback_.load(std::memory_order_acquire)) {
    unread_count_.fetch_add(1, std::memory_order_seq_cst);
    if (!has_callback_.load(std::memory_order_seq_cst)) {
      return;
    }
    std::lock_guard<std::mutex> lock_mutex(event_mutex_);
    if (callback_ != nullptr) {
      const size_t pending = unread_count_.exchange(0, std::memory_order_acq_rel);
      if (pending > 0) {
        callback_(user_data_, pending);
      }
    }
    return;
  }

  // Trigger the user provided event callback if available.
  std::lock_guard<std::mutex> lock_mutex(event_mutex_);
  if (callback_ != nullptr) {
    const size_t pending = unread_count_.exchange(0, std::memory_order_acq_rel);
    callback_(user_data_, pending + 1);
  } else {
    unread_count_.fetch_add(1, std::memory_order_relaxed);
  }
}

///=============================================================================
void EventsManager::event_set_callback(
  rmw_zenoh_event_type_t event_id,
  rmw_event_callback_t callback,
  const void * user_data)
{
  if (event_id > ZENOH_EVENT_ID_MAX) {
    RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
      "RMW Zenoh is not correctly configured to handle rmw_zenoh_event_type_t [%d]. "
      "Report this bug.",
      event_id);
    return;
  }

  std::lock_guard<std::mutex> lock(event_mutex_);

  // Set the user callback data
  event_callback_[event_id] = callback;
  event_data_[event_id] = user_data;

  if (callback && event_unread_count_[event_id]) {
    // Push events happened before having assigned a callback
    callback(user_data, event_unread_count_[event_id]);
    event_unread_count_[event_id] = 0;
  }
  return;
}

///=============================================================================
void EventsManager::trigger_event_callback(rmw_zenoh_event_type_t event_id)
{
  if (event_id > ZENOH_EVENT_ID_MAX) {
    RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
      "RMW Zenoh is not correctly configured to handle rmw_zenoh_event_type_t [%d]. "
      "Report this bug.",
      event_id);
    return;
  }

  std::lock_guard<std::mutex> lock(event_mutex_);

  if (event_callback_[event_id] != nullptr) {
    event_callback_[event_id](event_data_[event_id], 1);
  } else {
    ++event_unread_count_[event_id];
  }
  return;
}

///=============================================================================
rmw_zenoh_event_status_t EventsManager::take_event_status(
  rmw_zenoh_event_type_t event_id)
{
  if (event_id > ZENOH_EVENT_ID_MAX) {
    RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
      "RMW Zenoh is not correctly configured to handle rmw_zenoh_event_type_t [%d]. "
      "Report this bug.",
      event_id);
    throw std::runtime_error("Invalid event_type");
  }

  std::lock_guard<std::mutex> lock(event_mutex_);
  // Create a copy to return before resetting counters.
  auto ret = event_statuses_[event_id];
  event_statuses_[event_id].current_count_change = 0;
  event_statuses_[event_id].total_count_change = 0;
  event_statuses_[event_id].changed = false;
  return ret;
}

///=============================================================================
void EventsManager::update_event_status(
  rmw_zenoh_event_type_t event_id,
  int32_t current_count_change)
{
  if (event_id > ZENOH_EVENT_ID_MAX) {
    RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
      "RMW Zenoh is not correctly configured to handle rmw_zenoh_event_type_t [%d]. "
      "Report this bug.",
      event_id);
    return;
  }

  {
    std::lock_guard<std::mutex> lock(event_mutex_);
    rmw_zenoh_event_status_t & status_to_update = event_statuses_[event_id];
    status_to_update.total_count += std::max(0, current_count_change);
    status_to_update.total_count_change += std::max(0, current_count_change);
    status_to_update.current_count += current_count_change;
    status_to_update.current_count_change += current_count_change;
    status_to_update.changed = true;
  }

  // Since we updated data, trigger event callback and guard condition if they are available
  trigger_event_callback(event_id);
  notify_event(event_id);
}

///=============================================================================
bool EventsManager::queue_has_data_and_attach_condition_if_not(
  rmw_zenoh_event_type_t event_id,
  rmw_wait_set_data_t * wait_set_data)
{
  if (event_id > ZENOH_EVENT_ID_MAX) {
    RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
      "RMW Zenoh is not correctly configured to handle rmw_zenoh_event_type_t [%d]. "
      "Report this bug.",
      event_id);
    return false;
  }

  std::lock_guard<std::mutex> lock(event_condition_mutex_);

  if (event_statuses_[event_id].changed) {
    return true;
  }

  wait_set_data_[event_id].insert(wait_set_data);

  return false;
}

///=============================================================================
bool EventsManager::detach_condition_and_event_queue_is_empty(
  rmw_zenoh_event_type_t event_id,
  rmw_wait_set_data_t * wait_set_data)
{
  if (event_id > ZENOH_EVENT_ID_MAX) {
    RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
      "RMW Zenoh is not correctly configured to handle rmw_zenoh_event_type_t [%d]. "
      "Report this bug.",
      event_id);
    return true;
  }

  std::lock_guard<std::mutex> lock(event_condition_mutex_);

  wait_set_data_[event_id].erase(wait_set_data);

  return !event_statuses_[event_id].changed;
}

///=============================================================================
void EventsManager::notify_event(rmw_zenoh_event_type_t event_id)
{
  if (event_id > ZENOH_EVENT_ID_MAX) {
    RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
      "RMW Zenoh is not correctly configured to handle rmw_zenoh_event_type_t [%d]. "
      "Report this bug.",
      event_id);
    return;
  }

  std::lock_guard<std::mutex> lock(event_condition_mutex_);
  wait_set_data_[event_id].notify_all();
}
}  // namespace rmw_zenoh_cpp
