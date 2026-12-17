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

#ifndef DETAIL__RMW_WAIT_SET_DATA_HPP_
#define DETAIL__RMW_WAIT_SET_DATA_HPP_

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <vector>

#include "rmw/rmw.h"

namespace rmw_zenoh_cpp
{

struct rmw_wait_set_data_t
{
  // The combination of condition_variable, condition_mutex, and triggered are used to make sure
  // there isn't a race in rmw_wait().  That could happen because of the following sequence:
  //
  // 1. Without taking a lock, rmw_wait() checks if any of the entities in the wait_set are ready,
  //    and if not attaches the condition_variable to it.
  // 2. It then takes the lock, and sleeps on the condition_variable.
  //
  // However, doing step 1 takes time, and checks in a particular order: guard_conditions, events,
  // subscriptions, services, clients. The race could happen because a subscription may come in
  // subscriptions have been checked in the above list (while services and clients are being
  // checked). In that case, rmw_wait() will unnecessarily go to sleep on the condition_variable,
  // even though something is ready. This increases the latency.
  //
  // To solve the issue, rmw_wait() still does all of the checking and attaching unlocked. However,
  // the "notify" method of each entity takes the condition_mutex lock, and in addition to kicking
  // the condition_variable it sets "triggered" in this structure to "true". Then after rmw_wait()
  // has finished attaching, it takes the lock and sets a predicate on the condition_variable so
  // that it will quit if wait_set_data->triggered is true. Thus, if one of the entities became
  // ready after we checked, the condition_variable will notice it and not go to sleep.
  //
  // This also deals with "spurious" wakeups, where the condition_variable was woken up even though
  // nothing in this wait_set became ready.

  std::condition_variable condition_variable;
  std::mutex condition_mutex;

  std::atomic<bool> triggered{false};

  rmw_context_t * context;
};

// Small-buffer-optimized set of attached wait sets.
// Avoids heap allocations in the common 0- or 1-wait-set case.
class WaitSetDataSet
{
public:
  void insert(rmw_wait_set_data_t * ws)
  {
    if (ws == nullptr || primary_ == ws) {
      return;
    }
    if (primary_ == nullptr) {
      primary_ = ws;
      return;
    }
    if (std::find(overflow_.begin(), overflow_.end(), ws) == overflow_.end()) {
      overflow_.push_back(ws);
    }
  }

  void erase(rmw_wait_set_data_t * ws)
  {
    if (primary_ == ws) {
      if (!overflow_.empty()) {
        primary_ = overflow_.back();
        overflow_.pop_back();
      } else {
        primary_ = nullptr;
      }
      return;
    }
    if (overflow_.empty()) {
      return;
    }
    auto it = std::find(overflow_.begin(), overflow_.end(), ws);
    if (it != overflow_.end()) {
      *it = overflow_.back();
      overflow_.pop_back();
    }
  }

  // Caller must hold the owning entity's mutex so each attached wait set
  // outlives the notify_one() call (detach acquires the same mutex).
  void notify_all() const
  {
    if (primary_ == nullptr) {
      return;
    }
    notify_one_ws(primary_);
    for (rmw_wait_set_data_t * ws : overflow_) {
      notify_one_ws(ws);
    }
  }

private:
  static void notify_one_ws(rmw_wait_set_data_t * ws)
  {
    // Wait sets are only reset to false when detached between rmw_wait() calls,
    // so once true while attached we can skip both the mutex and notify_one().
    if (ws->triggered.load(std::memory_order_acquire)) {
      return;
    }
    bool was_triggered = false;
    {
      std::lock_guard<std::mutex> wait_set_lock(ws->condition_mutex);
      was_triggered = ws->triggered.exchange(true, std::memory_order_release);
    }
    if (!was_triggered) {
      ws->condition_variable.notify_one();
    }
  }

  rmw_wait_set_data_t * primary_{nullptr};
  std::vector<rmw_wait_set_data_t *> overflow_;
};
}  // namespace rmw_zenoh_cpp

#endif  // DETAIL__RMW_WAIT_SET_DATA_HPP_
