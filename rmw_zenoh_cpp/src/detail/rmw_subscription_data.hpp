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

#ifndef DETAIL__RMW_SUBSCRIPTION_DATA_HPP_
#define DETAIL__RMW_SUBSCRIPTION_DATA_HPP_

#include <algorithm>
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include <zenoh.hxx>

#include "event.hpp"
#include "graph_cache.hpp"
#include "liveliness_utils.hpp"
#include "message_type_support.hpp"
#include "attachment_helpers.hpp"
#include "type_support_common.hpp"
#include "zenoh_utils.hpp"

#include "rcutils/allocator.h"

#include "rmw/rmw.h"
#include "rmw/ret_types.h"

namespace rmw_zenoh_cpp
{
///=============================================================================
class SubscriptionData final : public std::enable_shared_from_this<SubscriptionData>
{
public:
  struct Message
  {
    explicit Message(
      const zenoh::Bytes & bytes,
      uint64_t recv_ts,
      AttachmentData && attachment);

    Message(Message &&) = default;
    Message & operator=(Message &&) = default;
    Message(const Message &) = delete;
    Message & operator=(const Message &) = delete;

    ~Message() = default;

    Payload payload;
    uint64_t recv_timestamp;
    AttachmentData attachment;
  };

  // Make a shared_ptr of SubscriptionData.
  static std::shared_ptr<SubscriptionData> make(
    std::shared_ptr<zenoh::Session> session,
    std::shared_ptr<GraphCache> graph_cache,
    const rmw_node_t * const node,
    liveliness::NodeInfo node_info,
    std::size_t node_id,
    std::size_t Subscription_id,
    const std::string & topic_name,
    const rosidl_message_type_support_t * type_support,
    const rmw_qos_profile_t * qos_profile,
    const rmw_subscription_options_t & sub_options);

  // Get a copy of the gid_hash of this SubscriptionData's liveliness::Entity.
  std::size_t gid_hash() const;

  // Borrow the immutable TopicInfo owned by this SubscriptionData's Entity.
  const liveliness::TopicInfo & topic_info() const;

  // Returns true if liveliness token is still valid.
  bool liveliness_is_valid() const;

  // Get the events manager of this SubscriptionData.
  std::shared_ptr<EventsManager> events_mgr() const;

  // Shutdown this SubscriptionData.
  rmw_ret_t shutdown();

  // Check if this SubscriptionData is shutdown.
  bool is_shutdown() const;

  // Add a new message to the queue.
  void add_new_message(Message && msg, std::string_view topic_name);

  bool queue_has_data_and_attach_condition_if_not(rmw_wait_set_data_t * wait_set_data);

  bool detach_condition_and_queue_is_empty(rmw_wait_set_data_t * wait_set_data);

  rmw_ret_t take_one_message(
    void * ros_message,
    rmw_message_info_t * message_info,
    bool * taken);

  rmw_ret_t take_sequence(
    size_t count,
    rmw_message_sequence_t * message_sequence,
    rmw_message_info_sequence_t * message_info_sequence,
    size_t * taken);

  rmw_ret_t take_serialized_message(
    rmw_serialized_message_t * serialized_message,
    bool * taken,
    rmw_message_info_t * message_info);

  void set_on_new_message_callback(
    rmw_event_callback_t callback,
    const void * user_data);

  std::shared_ptr<GraphCache> graph_cache() const;

  // Destructor.
  ~SubscriptionData();

private:
  class MessageQueue
  {
public:
    static constexpr size_t kMaxRingDepth = 1024;

    MessageQueue(bool keep_all, size_t depth)
    : keep_all_(keep_all),
      max_depth_(keep_all ? 0 : std::max<size_t>(1, depth)),
      use_ring_(!keep_all && max_depth_ <= kMaxRingDepth)
    {
      if (use_ring_) {
        ring_.resize(max_depth_);
      }
    }

    bool empty() const noexcept {return count_ == 0;}
    size_t size() const noexcept {return count_;}
    size_t max_depth() const noexcept {return max_depth_;}
    bool keep_all() const noexcept {return keep_all_;}

    bool push_back(Message && msg, std::optional<Message> & evicted)
    {
      bool did_evict = false;
      if (use_ring_) {
        if (count_ == max_depth_) {
          evicted.emplace(std::move(*ring_[head_]));
          ring_[head_].reset();
          head_ = (head_ + 1 == max_depth_) ? 0 : head_ + 1;
          --count_;
          did_evict = true;
        }
        ring_[tail_].emplace(std::move(msg));
        tail_ = (tail_ + 1 == max_depth_) ? 0 : tail_ + 1;
        ++count_;
        return did_evict;
      }
      if (!keep_all_ && count_ >= max_depth_) {
        evicted.emplace(std::move(deque_.front()));
        deque_.pop_front();
        --count_;
        did_evict = true;
      }
      deque_.emplace_back(std::move(msg));
      ++count_;
      return did_evict;
    }

    Message pop_front()
    {
      if (use_ring_) {
        Message msg = std::move(*ring_[head_]);
        ring_[head_].reset();
        head_ = (head_ + 1 == max_depth_) ? 0 : head_ + 1;
        --count_;
        return msg;
      }
      Message msg = std::move(deque_.front());
      deque_.pop_front();
      --count_;
      return msg;
    }

    void push_front_if_room(Message && msg)
    {
      if (use_ring_) {
        if (count_ >= max_depth_) {
          return;
        }
        head_ = (head_ == 0) ? (max_depth_ - 1) : (head_ - 1);
        ring_[head_].emplace(std::move(msg));
        ++count_;
        return;
      }
      if (!keep_all_ && count_ >= max_depth_) {
        return;
      }
      deque_.emplace_front(std::move(msg));
      ++count_;
    }

private:
    bool keep_all_;
    size_t max_depth_;
    bool use_ring_;
    std::vector<std::optional<Message>> ring_;
    size_t head_{0};
    size_t tail_{0};
    size_t count_{0};
    std::deque<Message> deque_;
  };

  using SubVariant = std::variant<
    std::monostate,
    zenoh::Subscriber<void>,
    zenoh::ext::AdvancedSubscriber<void>>;

  SubscriptionData(
    const rmw_node_t * rmw_node,
    std::shared_ptr<GraphCache> graph_cache,
    std::shared_ptr<liveliness::Entity> entity,
    std::shared_ptr<zenoh::Session> session,
    const void * type_support_impl,
    std::unique_ptr<MessageTypeSupport> type_support,
    rmw_subscription_options_t sub_options);

  bool init();

  void fill_message_info(const Message & msg_data, rmw_message_info_t * message_info);

  rmw_ret_t deserialize_message(
    const Message & msg_data,
    void * ros_message,
    rmw_message_info_t * message_info);

  // Internal mutex.
  mutable std::mutex mutex_;
  // The parent node.
  const rmw_node_t * rmw_node_;
  // The graph cache.
  std::shared_ptr<GraphCache> graph_cache_;
  // The Entity generated for the subscription.
  std::shared_ptr<liveliness::Entity> entity_;
  // A shared session
  std::shared_ptr<zenoh::Session> sess_;
  // Plain Subscriber for VOLATILE, AdvancedSubscriber for TRANSIENT_LOCAL.
  SubVariant sub_;
  // Liveliness token for the subscription.
  std::optional<zenoh::LivelinessToken> token_;
  // Type support fields
  const void * type_support_impl_;
  std::unique_ptr<MessageTypeSupport> type_support_;
  // Subscription options.
  rmw_subscription_options_t sub_options_;
  MessageQueue message_queue_;
  // Inline single-publisher tracker; spills to map only when multiple publishers are seen.
  bool has_last_pub_{false};
  size_t last_pub_gid_hash_{0};
  int64_t last_pub_seq_{0};
  std::unordered_map<size_t, int64_t> last_known_published_msg_;
  // Per-subscriber reception sequence number counter, incremented on every take.
  std::atomic<uint64_t> reception_sn_;
  // Wait set data.
  WaitSetDataSet wait_set_data_;
  // Callback managers.
  DataCallbackManager data_callback_mgr_;
  // Lazily allocated on first rmw_subscription_event_init().
  mutable std::shared_ptr<EventsManager> events_mgr_;
  mutable int64_t pending_message_lost_{0};
  // Shutdown flag.
  bool is_shutdown_;
  // Whether the object has ever successfully been initialized.
  bool initialized_;
};
using SubscriptionDataPtr = std::shared_ptr<SubscriptionData>;
using SubscriptionDataConstPtr = std::shared_ptr<const SubscriptionData>;
}  // namespace rmw_zenoh_cpp

#endif  // DETAIL__RMW_SUBSCRIPTION_DATA_HPP_
