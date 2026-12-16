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
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "cdr.hpp"
#include "rmw_context_impl_s.hpp"
#include "message_type_support.hpp"
#include "logging_macros.hpp"
#include "qos.hpp"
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
    // Allow this publisher to be detected through liveliness.
    adv_pub_opts.publisher_detection = true;
    adv_pub_opts.cache = AdvancedPublisherOptions::CacheOptions::create_default();
    adv_pub_opts.cache->max_samples = adapted_qos_profile.depth;
    if (adapted_qos_profile.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE) {
      // If RELIABLE + TRANSIENT_LOCAL activate sample miss detection for subscriber
      // to detect missed samples and retrieve those from the Publisher cache.
      // HeartbeatSporadic is used to prevent excessive background traffic.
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

  std::string liveliness_keyexpr = entity->liveliness_keyexpr();
  auto token = session->liveliness_declare_token(
    zenoh::KeyExpr(liveliness_keyexpr),
    zenoh::Session::LivelinessDeclarationOptions::create_default(),
    &result);
  if (result != Z_OK) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Unable to create liveliness token for the publisher.");
    return nullptr;
  }

  return std::shared_ptr<PublisherData>(
    new PublisherData{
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
      std::move(message_type_support)
    });
}

///=============================================================================
PublisherData::PublisherData(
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
: rmw_publisher_(rmw_publisher),
  rmw_node_(rmw_node),
  entity_(std::move(entity)),
  sess_(std::move(sess)),
  pub_(std::move(pub)),
  matching_state_(std::move(matching_state)),
  matching_listener_(std::move(matching_listener)),
  token_(std::move(token)),
  is_transient_local_(is_transient_local),
  type_support_impl_(type_support_impl),
  type_support_(std::move(type_support)),
  sequence_number_(1),
  is_shutdown_(false)
{
  if (rmw_node_ != nullptr && rmw_node_->context != nullptr &&
    rmw_node_->context->impl != nullptr)
  {
    auto * context_impl = static_cast<rmw_context_impl_s *>(rmw_node_->context->impl);
    shm_ = context_impl->shm().get();
    buffer_pool_ = context_impl->serialization_buffer_pool();
    graph_cache_ = context_impl->graph_cache();
  }
}

///=============================================================================
std::optional<zenoh::ZShmMut> PublisherData::try_allocate_shm(ShmContext * shm, size_t size)
{
  if (shm == nullptr || size == 0 || size < shm->msgsize_threshold) {
    return std::nullopt;
  }
  if (shm->has_cached_provider()) {
    auto buf = shm->allocate_cached(size);
    if (!buf.has_value()) {
      RMW_ZENOH_LOG_DEBUG_NAMED(
        "rmw_zenoh_cpp", "Failed to allocate a SHM buffer, fallback to non-SHM");
    }
    return buf;
  }

  std::shared_ptr<zenoh::Session> local_sess;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_.load(std::memory_order_relaxed)) {
      return std::nullopt;
    }
    local_sess = sess_;
  }
  if (local_sess == nullptr) {
    return std::nullopt;
  }
  auto buf = shm->allocate(*local_sess, size);
  if (!buf.has_value()) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp", "Failed to allocate a SHM buffer, fallback to non-SHM");
  }
  return buf;
}

///=============================================================================
rmw_ret_t PublisherData::put_payload(zenoh::Bytes && payload, const void * trace_msg)
{
  const int64_t source_timestamp = rmw_zenoh_cpp::get_system_time_in_ns();
  zenoh::ZResult result = Z_OK;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_.load(std::memory_order_relaxed)) {
      RMW_SET_ERROR_MSG("Unable to publish as the publisher has been shutdown.");
      return RMW_RET_ERROR;
    }

    zenoh::Bytes attachment = rmw_zenoh_cpp::AttachmentData(
      sequence_number_++, source_timestamp, entity_->copy_gid()).serialize_to_zbytes();

    TRACEPOINT(rmw_publish, trace_msg);
    if (auto * plain_pub = std::get_if<zenoh::Publisher>(&pub_)) {
      auto opts = zenoh::Publisher::PutOptions::create_default();
      opts.attachment = std::move(attachment);
      plain_pub->put(std::move(payload), std::move(opts), &result);
    } else if (auto * adv_pub = std::get_if<zenoh::ext::AdvancedPublisher>(&pub_)) {
      auto opts = zenoh::ext::AdvancedPublisher::PutOptions::create_default();
      opts.put_options.attachment = std::move(attachment);
      adv_pub->put(std::move(payload), std::move(opts), &result);
    } else {
      RMW_SET_ERROR_MSG("Unable to publish as the publisher has been shutdown.");
      return RMW_RET_ERROR;
    }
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

  // Estimate serialized size and allocate/serialize outside mutex_.
  const size_t max_data_length = type_support_->get_estimated_serialized_size(
    ros_message,
    type_support_impl_);

  uint8_t * msg_bytes = nullptr;
  size_t buf_length = max_data_length;
  rcutils_allocator_t * allocator = &rmw_node_->context->options.allocator;

  std::optional<zenoh::ZShmMut> shm_buf = std::nullopt;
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

  // Get memory from SHM buffer if available. Use exact CDR length when allocating SHM
  // because zenoh-c 1.10.1 does not expose a truncate API on ZShmMut.
  if (shm != nullptr && max_data_length >= shm->msgsize_threshold) {
    const size_t shm_size = type_support_->get_exact_serialized_size(
      ros_message, type_support_impl_);
    shm_buf = try_allocate_shm(shm, shm_size);
    if (shm_buf.has_value()) {
      msg_bytes = reinterpret_cast<uint8_t *>(shm_buf->data());
      buf_length = shm_buf->len();
    }
  }

  if (!shm_buf.has_value()) {
    if (buffer_pool_ != nullptr) {
      pool_buf = buffer_pool_->allocate(max_data_length);
    }
    if (pool_buf.has_value() && pool_buf->data != nullptr) {
      msg_bytes = pool_buf->data;
    } else {
      void * data = allocator->allocate(max_data_length, allocator->state);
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
  // Ownership has been transferred to zenoh::Bytes (or returned to pool/allocator on empty/error).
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
    } else if (buffer_pool_ != nullptr) {
      auto pool_buf = buffer_pool_->allocate(data_length);
      if (pool_buf.has_value() && pool_buf->data != nullptr) {
        std::memcpy(pool_buf->data, serialized_message->buffer, data_length);
        payload = buffer_pool_->make_zbytes(*pool_buf, data_length);
      } else {
        ::z_bytes_copy_from_buf(
          zenoh::interop::as_owned_c_ptr(payload), serialized_message->buffer, data_length);
      }
    } else {
      ::z_bytes_copy_from_buf(
        zenoh::interop::as_owned_c_ptr(payload), serialized_message->buffer, data_length);
    }
  }

  return put_payload(std::move(payload), serialized_message);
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
  // The z_check function is now internal in zenoh-1.0.0 so we assume
  // the liveliness token is still initialized as long as this entity has
  // not been shutdown.
  return !is_shutdown_.load(std::memory_order_acquire);
}

///=============================================================================
std::shared_ptr<EventsManager> PublisherData::events_mgr() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (events_mgr_ == nullptr) {
    events_mgr_ = std::make_shared<EventsManager>();
  }
  return events_mgr_;
}

///=============================================================================
ShmContext * PublisherData::shm() const
{
  return shm_;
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
      entity_->topic_info().value().name_.c_str()
    );
  }
}

///=============================================================================
rmw_ret_t PublisherData::shutdown()
{
  std::shared_ptr<zenoh::Session> sess;
  PubVariant pub;
  std::optional<zenoh::MatchingListener<void>> matching_listener;
  std::optional<zenoh::LivelinessToken> token;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_.load(std::memory_order_relaxed)) {
      return RMW_RET_OK;
    }
    is_shutdown_.store(true, std::memory_order_release);
    token = std::move(token_);
    token_.reset();
    matching_listener = std::move(matching_listener_);
    matching_listener_.reset();
    pub = std::move(pub_);
    pub_.emplace<std::monostate>();
    sess = std::move(sess_);
  }

  rmw_ret_t ret = RMW_RET_OK;
  // Unregister this publisher from the ROS graph outside mutex_.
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
