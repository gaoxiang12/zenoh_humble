// Copyright 2023 Open Source Robotics Foundation, Inc.
// Copyright 2016-2018 Proyectos y Sistemas de Mantenimiento SL (eProsima).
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

#include <mutex>

#include "guard_condition.hpp"
#include "rmw_wait_set_data.hpp"

namespace rmw_zenoh_cpp
{
///=============================================================================
GuardCondition::GuardCondition()
: has_triggered_(false)
{
}

///=============================================================================
void GuardCondition::trigger()
{
  std::lock_guard<std::mutex> lock(internal_mutex_);

  // the change to has_triggered_ needs to be mutually exclusive with
  // rmw_wait() which checks has_triggered_ and decides if wait() needs to
  // be called
  has_triggered_.store(true, std::memory_order_release);

  wait_set_data_.notify_all();
}

///=============================================================================
bool GuardCondition::consume_trigger() noexcept
{
  if (!has_triggered_.load(std::memory_order_acquire)) {
    return false;
  }
  std::lock_guard<std::mutex> lock(internal_mutex_);
  return has_triggered_.exchange(false, std::memory_order_acq_rel);
}

///=============================================================================
bool GuardCondition::check_and_attach_condition_if_not(rmw_wait_set_data_t * wait_set_data)
{
  std::lock_guard<std::mutex> lock(internal_mutex_);
  if (has_triggered_.load(std::memory_order_relaxed)) {
    return true;
  }

  wait_set_data_.insert(wait_set_data);

  return false;
}

///=============================================================================
bool GuardCondition::detach_condition_and_is_trigger_set(rmw_wait_set_data_t * wait_set_data)
{
  std::lock_guard<std::mutex> lock(internal_mutex_);
  wait_set_data_.erase(wait_set_data);

  return has_triggered_.exchange(false, std::memory_order_acq_rel);
}

}  // namespace rmw_zenoh_cpp
