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

#ifndef DETAIL__RMW_PUBLISHER_DATA_HPP_
#define DETAIL__RMW_PUBLISHER_DATA_HPP_

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <variant>

#include <zenoh.hxx>

#include "attachment_helpers.hpp"
#include "event.hpp"
#include "graph_cache.hpp"
#include "liveliness_utils.hpp"
#include "message_type_support.hpp"
#include "type_support_common.hpp"
#include "zenoh_utils.hpp"

#include "rcutils/allocator.h"

#include "rmw/rmw.h"
#include "rmw/ret_types.h"

namespace rmw_zenoh_cpp
{
///=============================================================================
class PublisherData final : public std::enable_shared_from_this<PublisherData>
{
private:
  class PassKey
  {
    friend class PublisherData;
    PassKey() = default;
  };

  struct MatchingState
  {
    std::mutex mutex;
    bool callback_seen{false};
    std::atomic<bool> matching{false};
  };

  using PubVariant = std::variant<
    std::monostate,
    zenoh::Publisher,
    zenoh::ext::AdvancedPublisher>;

public:
  // Make a shared_ptr of PublisherData (single allocation with PassKey).
  static std::shared_ptr<PublisherData> make(
    std::shared_ptr<zenoh::Session> session,
    const rmw_publisher_t * const rmw_publisher,
    const rmw_node_t * const node,
    liveliness::NodeInfo node_info,
    std::size_t node_id,
    std::size_t publisher_id,
    const std::string & topic_name,
    const rosidl_message_type_support_t * type_support,
    const rmw_qos_profile_t * qos_profile);

  // Constructor gated by PassKey so std::make_shared can co-locate the control block.
  PublisherData(
    PassKey,
    const rmw_publisher_t * const rmw_publisher,
    const rmw_node_t * rmw_node,
    std::shared_ptr<liveliness::Entity> entity,
    std::shared_ptr<zenoh::Session> session,
    PubVariant pub,
    std::optional<zenoh::MatchingListener<void>> matching_listener,
    std::shared_ptr<MatchingState> matching_state,
    zenoh::LivelinessToken token,
    bool is_transient_local,
    const void * type_support_impl,
    std::unique_ptr<MessageTypeSupport> type_support);

  // Publish a ROS message.
  rmw_ret_t publish(
    const void * ros_message,
    ShmContext * shm);

  // Publish a serialized ROS message.
  rmw_ret_t publish_serialized_message(
    const rmw_serialized_message_t * serialized_message,
    ShmContext * shm);

  // Loaned message API (supported for ROS 2 plain POD types).
  bool can_loan_messages() const noexcept;
  rmw_ret_t borrow_loaned_message(void ** ros_message);
  rmw_ret_t return_loaned_message(void * loaned_message);
  rmw_ret_t publish_loaned_message(void * loaned_message);

  // Get a copy of the gid_hash of this PublisherData's liveliness::Entity.
  std::size_t gid_hash() const;

  // Borrow the immutable TopicInfo owned by this PublisherData's Entity.
  const liveliness::TopicInfo & topic_info() const;

  // Return a copy of the GID of this publisher.
  std::array<uint8_t, 16> copy_gid() const;

  // Returns true if liveliness token is still valid.
  bool liveliness_is_valid() const;

  // Get the events manager of this PublisherData.
  std::shared_ptr<EventsManager> events_mgr() const;

  // Return cached SHM context pointer (nullptr if SHM is disabled).
  ShmContext * shm() const noexcept {return shm_.get();}

  // Return graph cache associated with this publisher's context.
  std::shared_ptr<GraphCache> graph_cache() const;

  // Shutdown this PublisherData.
  rmw_ret_t shutdown();

  // Check if this PublisherData is shutdown.
  bool is_shutdown() const;

  // Destructor.
  ~PublisherData();

private:
  struct LoanedEntry
  {
    void * ptr{nullptr};
    std::optional<zenoh::ZShmMut> shm;
    std::optional<BufferPool::Buffer> pool;
    uint8_t * heap{nullptr};
    size_t size{0};
  };

  static constexpr size_t kShutdownBit = size_t{1} << (sizeof(size_t) * 8 - 1);
  static constexpr size_t kInlineLoans = 4;

  bool try_enter_io() noexcept;
  void leave_io() noexcept;

  std::optional<zenoh::ZShmMut> try_allocate_shm(ShmContext * shm, size_t size);

  rmw_ret_t put_payload(zenoh::Bytes && payload, const void * trace_msg);

  bool store_loaned(LoanedEntry && entry);
  std::optional<LoanedEntry> take_loaned(void * ptr);
  void release_loaned(LoanedEntry && entry) noexcept;

  // Lock-free in-flight counter guarding pub_/sess_ against shutdown() without
  // holding a mutex across Zenoh put() (safe under blocking/intra-process calls).
  std::atomic<size_t> in_flight_{0};
  std::mutex shutdown_mutex_;
  std::condition_variable shutdown_cv_;
  // Shutdown flag.
  std::atomic<bool> is_shutdown_;
  // The rmw publisher
  const rmw_publisher_t * rmw_publisher_;
  // The parent node.
  const rmw_node_t * rmw_node_;
  // The Entity generated for the publisher.
  std::shared_ptr<liveliness::Entity> entity_;
  // Pre-populated 33-byte attachment suffix containing GID.
  AttachmentData::SerializedTemplate attachment_template_;
  // A shared session.
  std::shared_ptr<zenoh::Session> sess_;
  // Plain Publisher for VOLATILE, AdvancedPublisher for TRANSIENT_LOCAL.
  // Declared before matching_listener_ so listener is destroyed first.
  PubVariant pub_;
  // Matching state & listener for VOLATILE publishers (skip work when unmatched).
  std::shared_ptr<MatchingState> matching_state_;
  std::optional<zenoh::MatchingListener<void>> matching_listener_;
  // Liveliness token for the publisher.
  std::optional<zenoh::LivelinessToken> token_;
  // Whether this publisher uses TRANSIENT_LOCAL durability.
  bool is_transient_local_;
  // Cached context-owned resources (shared_ptr keeps ShmContext alive safely).
  std::shared_ptr<ShmContext> shm_;
  std::unique_ptr<ImageShmPool> image_shm_pool_;
  std::shared_ptr<BufferPool> buffer_pool_;
  std::shared_ptr<GraphCache> graph_cache_;
  // Type support fields
  const void * type_support_impl_;
  std::unique_ptr<MessageTypeSupport> type_support_;
  // Lazily allocated on first rmw_publisher_event_init().
  mutable std::mutex events_mutex_;
  mutable std::shared_ptr<EventsManager> events_mgr_;
  std::atomic<size_t> sequence_number_;
  // Active loaned publisher buffers (inline fast path for <= kInlineLoans).
  std::mutex loan_mutex_;
  std::array<std::optional<LoanedEntry>, kInlineLoans> loaned_inline_;
  std::unordered_map<void *, LoanedEntry> loaned_overflow_;
};
using PublisherDataPtr = std::shared_ptr<PublisherData>;
using PublisherDataConstPtr = std::shared_ptr<const PublisherData>;
}  // namespace rmw_zenoh_cpp

#endif  // DETAIL__RMW_PUBLISHER_DATA_HPP_
