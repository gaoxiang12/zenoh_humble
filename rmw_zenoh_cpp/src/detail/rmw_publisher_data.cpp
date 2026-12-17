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

#include "rmw_publisher_data.hpp"

#include <fastcdr/FastBuffer.h>

#include <array>
#include <atomic>
#include <cinttypes>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>

#include "cdr.hpp"
#include "logging_macros.hpp"
#include "message_type_support.hpp"
#include "qos.hpp"
#include "rmw_context_impl_s.hpp"
#include "zenoh_config.hpp"
#include "zenoh_utils.hpp"

#include "rcpputils/scope_exit.hpp"

#include "rmw/error_handling.h"
#include "rmw/get_topic_endpoint_info.h"
#include "rmw/impl/cpp/macros.hpp"

#include "tracetools/tracetools.h"

namespace rmw_zenoh_cpp
{
// Period (ms) of heartbeats sent for detection of lost samples
// by a RELIABLE + TRANSIENT_LOCAL Publisher
#define SAMPLE_MISS_DETECTION_HEARTBEAT_PERIOD 500

///=============================================================================
std::shared_ptr<PublisherData> PublisherData::make(
  std::shared_ptr<zenoh::Session> session,
  const rmw_publisher_t * const rmw_publisher,
  const rmw_node_t * const node,
  liveliness::NodeInfo node_info,
  std::size_t node_id,
  std::size_t publisher_id,
  const std::string & topic_name,
  const rosidl_message_type_support_t * type_support,
  const rmw_qos_profile_t * qos_profile)
{
  rmw_qos_profile_t adapted_qos_profile = *qos_profile;
  rmw_ret_t ret = QoS::get().best_available_qos(
    node, topic_name.c_str(), &adapted_qos_profile, rmw_get_subscriptions_info_by_topic);
  if (RMW_RET_OK != ret) {
    return nullptr;
  }

  auto callbacks = static_cast<const message_type_support_callbacks_t *>(type_support->data);
  auto message_type_support = std::make_unique<MessageTypeSupport>(callbacks);

  // Humble doesn't support type hash, but we leave it in place as a constant so we don't have to
  // change the graph and liveliness token code.
  const char * type_hash_c_str = "TypeHashNotSupported";

  std::size_t domain_id = node_info.domain_id_;
  auto entity = liveliness::Entity::make(
    session->get_zid(),
    std::to_string(node_id),
    std::to_string(publisher_id),
    liveliness::EntityType::Publisher,
    std::move(node_info),
    liveliness::TopicInfo{
      std::move(domain_id),
      topic_name,
      message_type_support->get_name(),
      type_hash_c_str,
      adapted_qos_profile}
  );
  if (entity == nullptr) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Unable to generate keyexpr for liveliness token for the publisher %s.",
      topic_name.c_str());
    return nullptr;
  }

  const bool is_transient_local =
    (adapted_qos_profile.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);

  zenoh::KeyExpr pub_ke(entity->topic_info()->topic_keyexpr_);
  // Set congestion_control to BLOCK if appropriate.
  auto pub_opts = zenoh::Session::PublisherOptions::create_default();
  pub_opts.congestion_control = Z_CONGESTION_CONTROL_DROP;
  pub_opts.is_express = zenoh_enable_express();
  if (adapted_qos_profile.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE) {
    pub_opts.reliability = Z_RELIABILITY_RELIABLE;
    if (adapted_qos_profile.history == RMW_QOS_POLICY_HISTORY_KEEP_ALL) {
      pub_opts.congestion_control = Z_CONGESTION_CONTROL_BLOCK;
    }
  } else {
    pub_opts.reliability = Z_RELIABILITY_BEST_EFFORT;
  }

  zenoh::ZResult result = Z_OK;
  // Declared before matching_listener so matching_listener is destroyed first on early exit.
  PubVariant pub;
  std::shared_ptr<MatchingState> matching_state;
  std::optional<zenoh::MatchingListener<void>> matching_listener;

  if (is_transient_local) {
    using AdvancedPublisherOptions = zenoh::ext::SessionExt::AdvancedPublisherOptions;
    using SampleMissDetectionOptions = AdvancedPublisherOptions::SampleMissDetectionOptions;
    auto adv_pub_opts = AdvancedPublisherOptions::create_default();
    adv_pub_opts.publisher_detection = true;
    adv_pub_opts.cache = AdvancedPublisherOptions::CacheOptions::create_default();
    adv_pub_opts.cache->max_samples = adapted_qos_profile.depth;
    if (adapted_qos_profile.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE) {
      adv_pub_opts.sample_miss_detection = SampleMissDetectionOptions{};
      adv_pub_opts.sample_miss_detection->heartbeat =
        SampleMissDetectionOptions::HeartbeatSporadic{
        SAMPLE_MISS_DETECTION_HEARTBEAT_PERIOD};
    }
    adv_pub_opts.publisher_options = pub_opts;
    pub.emplace<zenoh::ext::AdvancedPublisher>(
      session->ext().declare_advanced_publisher(pub_ke, std::move(adv_pub_opts), &result));
    if (result != Z_OK) {
      RMW_SET_ERROR_MSG("unable to create zenoh publisher cache");
      return nullptr;
    }
  } else {
    auto & plain_pub = pub.emplace<zenoh::Publisher>(
      session->declare_publisher(pub_ke, std::move(pub_opts), &result));
    if (result != Z_OK) {
      RMW_SET_ERROR_MSG("Unable to create Zenoh publisher.");
      return nullptr;
    }
    matching_state = std::make_shared<MatchingState>();
#if defined(ZENOHCXX_ZENOHC) || Z_FEATURE_MATCHING == 1
    zenoh::ZResult ml_res = Z_OK;
    matching_listener = plain_pub.declare_matching_listener(
      [ms = matching_state](const zenoh::MatchingStatus & status) {
        std::lock_guard<std::mutex> lock(ms->mutex);
        ms->callback_seen = true;
        ms->matching.store(status.matching, std::memory_order_release);
      },
      zenoh::closures::none,
      &ml_res);
    if (ml_res == Z_OK) {
      zenoh::ZResult gs_res = Z_OK;
      const auto status = plain_pub.get_matching_status(&gs_res);
      std::lock_guard<std::mutex> lock(matching_state->mutex);
      if (!matching_state->callback_seen) {
        matching_state->matching.store(
          gs_res != Z_OK || status.matching, std::memory_order_release);
      }
    } else {
      matching_listener.reset();
      matching_state->matching.store(true, std::memory_order_release);
    }
#else
    matching_state->matching.store(true, std::memory_order_release);
#endif
  }

  auto token = session->liveliness_declare_token(
    zenoh::KeyExpr(entity->liveliness_keyexpr()),
    zenoh::Session::LivelinessDeclarationOptions::create_default(),
    &result);
  if (result != Z_OK) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Unable to create liveliness token for the publisher.");
    return nullptr;
  }

  return std::make_shared<PublisherData>(
    PassKey{},
    rmw_publisher,
    node,
    std::move(entity),
    std::move(session),
    std::move(pub),
    std::move(matching_listener),
    std::move(matching_state),
    std::move(token),
    is_transient_local,
    type_support->data,
    std::move(message_type_support));
}

///=============================================================================
PublisherData::PublisherData(
  PassKey,
  const rmw_publisher_t * const rmw_publisher,
  const rmw_node_t * rmw_node,
  std::shared_ptr<liveliness::Entity> entity,
  std::shared_ptr<zenoh::Session> sess,
  PubVariant pub,
  std::optional<zenoh::MatchingListener<void>> matching_listener,
  std::shared_ptr<MatchingState> matching_state,
  zenoh::LivelinessToken token,
  bool is_transient_local,
  const void * type_support_impl,
  std::unique_ptr<MessageTypeSupport> type_support)
: is_shutdown_(false),
  rmw_publisher_(rmw_publisher),
  rmw_node_(rmw_node),
  entity_(std::move(entity)),
  attachment_template_(AttachmentData::make_template(entity_->copy_gid())),
  sess_(std::move(sess)),
  pub_(std::move(pub)),
  matching_state_(std::move(matching_state)),
  matching_listener_(std::move(matching_listener)),
  token_(std::move(token)),
  is_transient_local_(is_transient_local),
  type_support_impl_(type_support_impl),
  type_support_(std::move(type_support)),
  sequence_number_(1)
{
  if (rmw_node_ != nullptr && rmw_node_->context != nullptr &&
    rmw_node_->context->impl != nullptr)
  {
    auto * context_impl = static_cast<rmw_context_impl_s *>(rmw_node_->context->impl);
    shm_ = context_impl->shm();
    buffer_pool_ = context_impl->serialization_buffer_pool();
    graph_cache_ = context_impl->graph_cache();
    // Both typed and serialized publishes use these resources. Keep the wire type,
    // discovery, and QoS unchanged. Compressed previews use the ordinary pools.
    const std::string_view type_name(type_support_->get_name());
    if (type_name == "sensor_msgs::msg::dds_::Image_" ||
      type_name == "sensor_msgs__msg::dds_::Image_")
    {
      if (const size_t bytes = zenoh_image_pool_size()) {
        if (shm_) {
          image_shm_pool_ = std::make_unique<ImageShmPool>(bytes, shm_->init_eager);
          // Overflow goes to the allocator, never evict other topics' cached buffers.
          buffer_pool_.reset();
        } else {
          buffer_pool_ = std::make_shared<BufferPool>(bytes);
        }
      }
    }
  }
}

///=============================================================================
bool PublisherData::try_enter_io() noexcept
{
  const size_t prev = in_flight_.fetch_add(1, std::memory_order_acquire);
  if ((prev & kShutdownBit) != 0) {
    leave_io();
    return false;
  }
  return true;
}

///=============================================================================
void PublisherData::leave_io() noexcept
{
  const size_t prev = in_flight_.fetch_sub(1, std::memory_order_release);
  if (prev == (kShutdownBit | 1)) {
    std::lock_guard<std::mutex> lock(shutdown_mutex_);
    shutdown_cv_.notify_all();
  }
}

///=============================================================================
std::optional<zenoh::ZShmMut> PublisherData::try_allocate_shm(ShmContext * shm, size_t size)
{
  if (shm == nullptr || size == 0 || size < shm->msgsize_threshold) {
    return std::nullopt;
  }
  if (image_shm_pool_) {
    auto frame = image_shm_pool_->allocate(size);
    if (!frame) {
      RMW_ZENOH_LOG_DEBUG_NAMED(
        "rmw_zenoh_cpp", "Image SHM pool cannot fit %zu bytes on %s, using heap.",
        size, entity_->topic_info()->name_.c_str());
    }
    return frame;
  }
  if (shm->has_cached_provider()) {
    auto buf = shm->allocate_cached(size);
    if (!buf.has_value()) {
      RMW_ZENOH_LOG_DEBUG_NAMED(
        "rmw_zenoh_cpp", "Failed to allocate a SHM buffer, fallback to non-SHM");
    }
    return buf;
  }

  if (!try_enter_io()) {
    return std::nullopt;
  }
  auto guard = rcpputils::make_scope_exit([this]() {leave_io();});
  if (sess_ == nullptr) {
    return std::nullopt;
  }
  auto buf = shm->allocate(*sess_, size);
  if (!buf.has_value()) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp", "Failed to allocate a SHM buffer, fallback to non-SHM");
  }
  return buf;
}

///=============================================================================
rmw_ret_t PublisherData::put_payload(zenoh::Bytes && payload, const void * trace_msg)
{
  if (!try_enter_io()) {
    RMW_SET_ERROR_MSG("Unable to publish as the publisher has been shutdown.");
    return RMW_RET_ERROR;
  }

  const int64_t seq = static_cast<int64_t>(
    sequence_number_.fetch_add(1, std::memory_order_relaxed));
  const int64_t source_timestamp = rmw_zenoh_cpp::get_system_time_in_ns();
  zenoh::Bytes attachment = AttachmentData::serialize_from_template(
    attachment_template_, seq, source_timestamp);

  (void)trace_msg;
  TRACEPOINT(rmw_publish, trace_msg);

  zenoh::ZResult result = Z_OK;
  bool valid_pub = true;
  if (auto * plain_pub = std::get_if<zenoh::Publisher>(&pub_)) {
    auto opts = zenoh::Publisher::PutOptions::create_default();
    opts.attachment = std::move(attachment);
    plain_pub->put(std::move(payload), std::move(opts), &result);
  } else if (auto * adv_pub = std::get_if<zenoh::ext::AdvancedPublisher>(&pub_)) {
    auto opts = zenoh::ext::AdvancedPublisher::PutOptions::create_default();
    opts.put_options.attachment = std::move(attachment);
    adv_pub->put(std::move(payload), std::move(opts), &result);
  } else {
    valid_pub = false;
  }
  leave_io();

  if (!valid_pub) {
    RMW_SET_ERROR_MSG("Unable to publish as the publisher has been shutdown.");
    return RMW_RET_ERROR;
  }
  if (result != Z_OK) {
    if (result == Z_ESESSION_CLOSED) {
      RMW_ZENOH_LOG_WARN_NAMED(
        "rmw_zenoh_cpp",
        "unable to publish message since the zenoh session is closed");
    } else {
      RMW_SET_ERROR_MSG("unable to publish message");
      return RMW_RET_ERROR;
    }
  }
  return RMW_RET_OK;
}

///=============================================================================
rmw_ret_t PublisherData::publish(
  const void * ros_message,
  ShmContext * shm)
{
  if (is_shutdown_.load(std::memory_order_acquire)) {
    RMW_SET_ERROR_MSG("Unable to publish as the publisher has been shutdown.");
    return RMW_RET_ERROR;
  }
  if (!is_transient_local_ && matching_state_ != nullptr &&
    !matching_state_->matching.load(std::memory_order_acquire))
  {
    return RMW_RET_OK;
  }

  // Exact CDR length is computed once for both plain (cached) and non-plain messages.
  const size_t exact_data_length = type_support_->get_estimated_serialized_size(
    ros_message,
    type_support_impl_);

  // Try direct serialization into SHM when above threshold.
  std::optional<zenoh::ZShmMut> shm_buf = std::nullopt;
  if (shm != nullptr && exact_data_length >= shm->msgsize_threshold) {
    shm_buf = try_allocate_shm(shm, exact_data_length);
  }

  // Small-message stack-buffer fast path: avoid BufferPool shard + FFI drop overhead.
  if (!shm_buf.has_value() && exact_data_length <= kSmallMessageStackThreshold) {
    alignas(8) uint8_t stack_buf[kSmallMessageStackThreshold];
    eprosima::fastcdr::FastBuffer fastbuffer(
      reinterpret_cast<char *>(stack_buf), exact_data_length);
    rmw_zenoh_cpp::Cdr ser(fastbuffer);
    if (!type_support_->serialize_ros_message(ros_message, ser.get_cdr(), type_support_impl_)) {
      RMW_SET_ERROR_MSG("could not serialize ROS message");
      return RMW_RET_ERROR;
    }
    const size_t data_length = ser.get_serialized_data_length();
    zenoh::Bytes payload = make_zbytes_copy(stack_buf, data_length);
    return put_payload(std::move(payload), ros_message);
  }

  uint8_t * msg_bytes = nullptr;
  size_t buf_length = exact_data_length;
  rcutils_allocator_t * allocator = &rmw_node_->context->options.allocator;
  std::optional<BufferPool::Buffer> pool_buf = std::nullopt;

  auto always_free_msg_bytes = rcpputils::make_scope_exit(
    [&msg_bytes, allocator, &shm_buf, &pool_buf, & buffer_pool = buffer_pool_]() {
      if (shm_buf.has_value()) {
        return;
      }
      if (pool_buf.has_value() && pool_buf->data != nullptr && buffer_pool != nullptr) {
        buffer_pool->deallocate(*pool_buf);
        return;
      }
      if (msg_bytes != nullptr) {
        allocator->deallocate(msg_bytes, allocator->state);
      }
    });

  if (shm_buf.has_value()) {
    msg_bytes = reinterpret_cast<uint8_t *>(shm_buf->data());
    buf_length = shm_buf->len();
  } else {
    if (buffer_pool_ != nullptr) {
      pool_buf = buffer_pool_->allocate(exact_data_length);
    }
    if (pool_buf.has_value() && pool_buf->data != nullptr) {
      msg_bytes = pool_buf->data;
    } else {
      void * data = allocator->allocate(exact_data_length, allocator->state);
      RMW_CHECK_FOR_NULL_WITH_MSG(
        data, "failed to allocate serialization buffer", return RMW_RET_BAD_ALLOC);
      msg_bytes = static_cast<uint8_t *>(data);
    }
  }

  RMW_CHECK_FOR_NULL_WITH_MSG(
    msg_bytes, "bytes for message is null", return RMW_RET_BAD_ALLOC);

  eprosima::fastcdr::FastBuffer fastbuffer(reinterpret_cast<char *>(msg_bytes), buf_length);
  rmw_zenoh_cpp::Cdr ser(fastbuffer);
  if (!type_support_->serialize_ros_message(
      ros_message,
      ser.get_cdr(),
      type_support_impl_))
  {
    RMW_SET_ERROR_MSG("could not serialize ROS message");
    return RMW_RET_ERROR;
  }

  const size_t data_length = ser.get_serialized_data_length();

  zenoh::Bytes payload;
  if (shm_buf.has_value()) {
    if (data_length < shm_buf->len()) {
      std::memset(msg_bytes + data_length, 0, shm_buf->len() - data_length);
    }
    payload = zenoh::Bytes(std::move(*shm_buf));
  } else if (pool_buf.has_value() && pool_buf->data != nullptr) {
    payload = buffer_pool_->make_zbytes(*pool_buf, data_length);
  } else {
    payload = make_zbytes_from_allocator(msg_bytes, data_length, allocator);
  }
  always_free_msg_bytes.cancel();

  return put_payload(std::move(payload), ros_message);
}

///=============================================================================
rmw_ret_t PublisherData::publish_serialized_message(
  const rmw_serialized_message_t * serialized_message,
  ShmContext * shm)
{
  if (is_shutdown_.load(std::memory_order_acquire)) {
    RMW_SET_ERROR_MSG("Unable to publish as the publisher has been shutdown.");
    return RMW_RET_ERROR;
  }
  if (!is_transient_local_ && matching_state_ != nullptr &&
    !matching_state_->matching.load(std::memory_order_acquire))
  {
    return RMW_RET_OK;
  }

  const size_t data_length = serialized_message->buffer_length;
  zenoh::Bytes payload;

  if (data_length > 0) {
    if (serialized_message->buffer == nullptr) {
      RMW_SET_ERROR_MSG("serialized message buffer is null");
      return RMW_RET_INVALID_ARGUMENT;
    }
    auto shm_buf = try_allocate_shm(shm, data_length);
    if (shm_buf.has_value()) {
      std::memcpy(shm_buf->data(), serialized_message->buffer, data_length);
      payload = zenoh::Bytes(std::move(*shm_buf));
    } else if (data_length <= kSmallMessageStackThreshold) {
      payload = make_zbytes_copy(serialized_message->buffer, data_length);
    } else if (buffer_pool_ != nullptr) {
      auto pool_buf = buffer_pool_->allocate(data_length);
      if (pool_buf.has_value() && pool_buf->data != nullptr) {
        std::memcpy(pool_buf->data, serialized_message->buffer, data_length);
        payload = buffer_pool_->make_zbytes(*pool_buf, data_length);
      } else {
        payload = make_zbytes_copy(serialized_message->buffer, data_length);
      }
    } else {
      payload = make_zbytes_copy(serialized_message->buffer, data_length);
    }
  }

  return put_payload(std::move(payload), serialized_message);
}

///=============================================================================
bool PublisherData::can_loan_messages() const noexcept
{
  return type_support_ != nullptr && type_support_->is_plain();
}

///=============================================================================
bool PublisherData::store_loaned(LoanedEntry && entry)
{
  std::lock_guard<std::mutex> lock(loan_mutex_);
  for (auto & slot : loaned_inline_) {
    if (!slot.has_value()) {
      slot.emplace(std::move(entry));
      return true;
    }
  }
  void * key = entry.ptr;
  return loaned_overflow_.emplace(key, std::move(entry)).second;
}

///=============================================================================
std::optional<PublisherData::LoanedEntry> PublisherData::take_loaned(void * ptr)
{
  std::lock_guard<std::mutex> lock(loan_mutex_);
  for (auto & slot : loaned_inline_) {
    if (slot.has_value() && slot->ptr == ptr) {
      LoanedEntry entry = std::move(*slot);
      slot.reset();
      return entry;
    }
  }
  auto it = loaned_overflow_.find(ptr);
  if (it == loaned_overflow_.end()) {
    return std::nullopt;
  }
  LoanedEntry entry = std::move(it->second);
  loaned_overflow_.erase(it);
  return entry;
}

///=============================================================================
void PublisherData::release_loaned(LoanedEntry && entry) noexcept
{
  if (entry.shm.has_value()) {
    entry.shm.reset();
  } else if (entry.pool.has_value() && entry.pool->data != nullptr && buffer_pool_ != nullptr) {
    buffer_pool_->deallocate(*entry.pool);
  } else if (entry.heap != nullptr) {
    ::operator delete(entry.heap, std::align_val_t(8));
  }
}

///=============================================================================
rmw_ret_t PublisherData::borrow_loaned_message(void ** ros_message)
{
  if (!can_loan_messages()) {
    return RMW_RET_UNSUPPORTED;
  }
  if (is_shutdown_.load(std::memory_order_acquire)) {
    RMW_SET_ERROR_MSG("Unable to borrow loaned message as the publisher has been shutdown.");
    return RMW_RET_ERROR;
  }

  const size_t padded_size = type_support_->padded_plain_data_size();
  LoanedEntry entry;
  entry.size = padded_size;

  if (shm_ != nullptr) {
    entry.shm = shm_->allocate_aligned_for_loan(padded_size);
    if (entry.shm.has_value()) {
      entry.ptr = entry.shm->data();
    }
  }
  if (entry.ptr == nullptr && buffer_pool_ != nullptr) {
    entry.pool = buffer_pool_->allocate(padded_size);
    if (entry.pool.has_value() && entry.pool->data != nullptr) {
      entry.ptr = entry.pool->data;
    }
  }
  if (entry.ptr == nullptr) {
    entry.heap = static_cast<uint8_t *>(
      ::operator new(padded_size, std::align_val_t(8), std::nothrow));
    if (entry.heap == nullptr) {
      RMW_SET_ERROR_MSG("failed to allocate loaned message buffer");
      return RMW_RET_BAD_ALLOC;
    }
    entry.ptr = entry.heap;
  }

  // Zero-initialize so plain ROS 2 messages start in a deterministic state
  // (rclcpp::LoanedMessage does not run placement new when middleware loans).
  std::memset(entry.ptr, 0, padded_size);
  void * out_ptr = entry.ptr;
  store_loaned(std::move(entry));
  *ros_message = out_ptr;
  return RMW_RET_OK;
}

///=============================================================================
rmw_ret_t PublisherData::return_loaned_message(void * loaned_message)
{
  if (!can_loan_messages()) {
    return RMW_RET_UNSUPPORTED;
  }
  auto entry = take_loaned(loaned_message);
  if (!entry.has_value()) {
    RMW_SET_ERROR_MSG("loaned message pointer does not belong to this publisher");
    return RMW_RET_ERROR;
  }
  release_loaned(std::move(*entry));
  return RMW_RET_OK;
}

///=============================================================================
rmw_ret_t PublisherData::publish_loaned_message(void * loaned_message)
{
  if (!can_loan_messages()) {
    return RMW_RET_UNSUPPORTED;
  }
  auto entry = take_loaned(loaned_message);
  if (!entry.has_value()) {
    RMW_SET_ERROR_MSG("loaned message pointer does not belong to this publisher");
    return RMW_RET_ERROR;
  }
  if (is_shutdown_.load(std::memory_order_acquire)) {
    release_loaned(std::move(*entry));
    RMW_SET_ERROR_MSG("Unable to publish as the publisher has been shutdown.");
    return RMW_RET_ERROR;
  }
  if (!is_transient_local_ && matching_state_ != nullptr &&
    !matching_state_->matching.load(std::memory_order_acquire))
  {
    release_loaned(std::move(*entry));
    return RMW_RET_OK;
  }

  zenoh::Bytes data_bytes;
  if (entry->shm.has_value()) {
    data_bytes = zenoh::Bytes(std::move(*entry->shm));
  } else if (entry->pool.has_value() && entry->pool->data != nullptr && buffer_pool_ != nullptr) {
    data_bytes = buffer_pool_->make_zbytes(*entry->pool, entry->size);
  } else if (entry->heap != nullptr) {
    data_bytes = make_zbytes_from_aligned_heap(entry->heap, entry->size);
  }
  zenoh::Bytes payload = wrap_plain_loaned_payload(std::move(data_bytes));
  if (payload.size() == 0) {
    RMW_SET_ERROR_MSG("failed to wrap loaned message payload");
    return RMW_RET_ERROR;
  }
  return put_payload(std::move(payload), loaned_message);
}

///=============================================================================
std::size_t PublisherData::gid_hash() const
{
  return entity_->gid_hash();
}

///=============================================================================
const liveliness::TopicInfo & PublisherData::topic_info() const
{
  return entity_->topic_info().value();
}

std::array<uint8_t, 16> PublisherData::copy_gid() const
{
  return entity_->copy_gid();
}

///=============================================================================
bool PublisherData::liveliness_is_valid() const
{
  return !is_shutdown_.load(std::memory_order_acquire);
}

///=============================================================================
std::shared_ptr<EventsManager> PublisherData::events_mgr() const
{
  std::lock_guard<std::mutex> lock(events_mutex_);
  if (events_mgr_ == nullptr) {
    events_mgr_ = std::make_shared<EventsManager>();
  }
  return events_mgr_;
}

///=============================================================================
std::shared_ptr<GraphCache> PublisherData::graph_cache() const
{
  return graph_cache_;
}

///=============================================================================
PublisherData::~PublisherData()
{
  const rmw_ret_t ret = this->shutdown();
  if (ret != RMW_RET_OK) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Error destructing publisher /%s.",
      entity_->topic_info().value().name_.c_str());
  }
  std::lock_guard<std::mutex> lock(loan_mutex_);
  for (auto & slot : loaned_inline_) {
    if (slot.has_value()) {
      release_loaned(std::move(*slot));
      slot.reset();
    }
  }
  for (auto & [_, entry] : loaned_overflow_) {
    release_loaned(std::move(entry));
  }
  loaned_overflow_.clear();
}

///=============================================================================
rmw_ret_t PublisherData::shutdown()
{
  const size_t prev = in_flight_.fetch_or(kShutdownBit, std::memory_order_acq_rel);
  if ((prev & kShutdownBit) != 0) {
    return RMW_RET_OK;
  }
  is_shutdown_.store(true, std::memory_order_release);

  // Wait for any concurrent lock-free put_payload() / try_allocate_shm() to exit.
  if ((prev & ~kShutdownBit) != 0) {
    std::unique_lock<std::mutex> lock(shutdown_mutex_);
    shutdown_cv_.wait(
      lock, [this]() {
        return (in_flight_.load(std::memory_order_acquire) & ~kShutdownBit) == 0;
      });
  }

  std::optional<zenoh::LivelinessToken> token = std::move(token_);
  token_.reset();
  std::optional<zenoh::MatchingListener<void>> matching_listener = std::move(matching_listener_);
  matching_listener_.reset();
  PubVariant pub = std::move(pub_);
  pub_.emplace<std::monostate>();
  std::shared_ptr<zenoh::Session> sess = std::move(sess_);

  rmw_ret_t ret = RMW_RET_OK;
  zenoh::ZResult result = Z_OK;
  if (token.has_value()) {
    std::move(token).value().undeclare(&result);
    if (result != Z_OK) {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "Unable to undeclare the liveliness token for topic '%s'",
        entity_->topic_info().value().name_.c_str());
      ret = RMW_RET_ERROR;
    }
  }
  if (matching_listener.has_value()) {
    std::move(matching_listener).value().undeclare(&result);
    if (result != Z_OK) {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "Unable to undeclare the matching listener for topic '%s'",
        entity_->topic_info().value().name_.c_str());
    }
  }
  if (auto * plain_pub = std::get_if<zenoh::Publisher>(&pub)) {
    std::move(*plain_pub).undeclare(&result);
    if (result != Z_OK) {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "Unable to undeclare the publisher for topic '%s'",
        entity_->topic_info().value().name_.c_str());
      ret = RMW_RET_ERROR;
    }
  } else if (auto * adv_pub = std::get_if<zenoh::ext::AdvancedPublisher>(&pub)) {
    std::move(*adv_pub).undeclare(&result);
    if (result != Z_OK) {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "Unable to undeclare the publisher for topic '%s'",
        entity_->topic_info().value().name_.c_str());
      ret = RMW_RET_ERROR;
    }
  }

  return ret;
}

///=============================================================================
bool PublisherData::is_shutdown() const
{
  return is_shutdown_.load(std::memory_order_acquire);
}
}  // namespace rmw_zenoh_cpp
