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

#include "rmw_subscription_data.hpp"

#include <fastcdr/FastBuffer.h>

#include <algorithm>
#include <array>
#include <cinttypes>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "attachment_helpers.hpp"
#include "cdr.hpp"
#include "identifier.hpp"
#include "logging_macros.hpp"
#include "message_type_support.hpp"
#include "qos.hpp"
#include "rmw_context_impl_s.hpp"

#include "rmw/error_handling.h"
#include "rmw/get_topic_endpoint_info.h"
#include "rmw/impl/cpp/macros.hpp"

namespace rmw_zenoh_cpp
{
///=============================================================================
SubscriptionData::Message::Message(
  const zenoh::Bytes & p,
  uint64_t recv_ts,
  AttachmentData && attachment_)
: payload(p), recv_timestamp(recv_ts), attachment(std::move(attachment_))
{
}

///=============================================================================
std::shared_ptr<SubscriptionData> SubscriptionData::make(
  std::shared_ptr<zenoh::Session> session,
  std::shared_ptr<GraphCache> graph_cache,
  const rmw_node_t * const node,
  liveliness::NodeInfo node_info,
  std::size_t node_id,
  std::size_t subscription_id,
  const std::string & topic_name,
  const rosidl_message_type_support_t * type_support,
  const rmw_qos_profile_t * qos_profile,
  const rmw_subscription_options_t & sub_options)
{
  rmw_qos_profile_t adapted_qos_profile = *qos_profile;
  rmw_ret_t ret = QoS::get().best_available_qos(
    node, topic_name.c_str(), &adapted_qos_profile, rmw_get_publishers_info_by_topic);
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
    std::to_string(subscription_id),
    liveliness::EntityType::Subscription,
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
      "Unable to generate keyexpr for liveliness token for the subscription %s.",
      topic_name.c_str());
    return nullptr;
  }

  auto sub_data = std::make_shared<SubscriptionData>(
    PassKey{},
    node,
    std::move(graph_cache),
    std::move(entity),
    std::move(session),
    type_support->data,
    std::move(message_type_support),
    sub_options);

  if (!sub_data->init()) {
    return nullptr;
  }

  return sub_data;
}

///=============================================================================
SubscriptionData::SubscriptionData(
  PassKey,
  const rmw_node_t * rmw_node,
  std::shared_ptr<GraphCache> graph_cache,
  std::shared_ptr<liveliness::Entity> entity,
  std::shared_ptr<zenoh::Session> session,
  const void * type_support_impl,
  std::unique_ptr<MessageTypeSupport> type_support,
  rmw_subscription_options_t sub_options)
: rmw_node_(rmw_node),
  graph_cache_(std::move(graph_cache)),
  entity_(std::move(entity)),
  sess_(std::move(session)),
  type_support_impl_(type_support_impl),
  type_support_(std::move(type_support)),
  sub_options_(std::move(sub_options)),
  message_queue_(
    entity_->topic_info()->qos_.history == RMW_QOS_POLICY_HISTORY_KEEP_ALL,
    entity_->topic_info()->qos_.depth),
  reception_sn_(0),
  is_shutdown_(false),
  initialized_(false)
{
}

///=============================================================================
bool SubscriptionData::init()
{
  zenoh::ZResult result;
  zenoh::KeyExpr sub_ke(entity_->topic_info()->topic_keyexpr_, true, &result);
  if (result != Z_OK) {
    RMW_SET_ERROR_MSG("unable to create zenoh keyexpr.");
    return false;
  }

  rmw_context_impl_t * context_impl = static_cast<rmw_context_impl_t *>(rmw_node_->context->impl);
  sess_ = context_impl->session();

  std::weak_ptr<SubscriptionData> data_wp = shared_from_this();
  auto on_sample = [data_wp](const zenoh::Sample & sample) {
      auto sub_data = data_wp.lock();
      if (sub_data == nullptr) {
        const std::string_view ke = sample.get_keyexpr().as_string_view();
        RMW_ZENOH_LOG_ERROR_NAMED(
          "rmw_zenoh_cpp",
          "SubscriberCallback triggered over %.*s.",
          static_cast<int>(ke.size()), ke.data());
        return;
      }
      auto attachment = sample.get_attachment();
      if (!attachment.has_value()) {
        const std::string_view ke = sample.get_keyexpr().as_string_view();
        RMW_ZENOH_LOG_ERROR_NAMED(
          "rmw_zenoh_cpp",
          "Unable to obtain attachment for topic '%.*s'",
          static_cast<int>(ke.size()), ke.data());
        return;
      }

      AttachmentData attachment_data;
      if (!AttachmentData::try_parse(attachment.value().get(), attachment_data)) {
        const std::string_view ke = sample.get_keyexpr().as_string_view();
        RMW_ZENOH_LOG_ERROR_NAMED(
          "rmw_zenoh_cpp",
          "Invalid attachment for topic '%.*s'",
          static_cast<int>(ke.size()), ke.data());
        return;
      }
      sub_data->add_new_message(
        SubscriptionData::Message(
          sample.get_payload(),
          get_system_time_in_ns(),
          std::move(attachment_data)),
        sample.get_keyexpr().as_string_view());
    };

  auto base_sub_opts = zenoh::Session::SubscriberOptions::create_default();
  if (sub_options_.ignore_local_publications) {
#if defined(ZENOHCXX_ZENOHC) || Z_FEATURE_LOCAL_SUBSCRIBER == 1
    base_sub_opts.allowed_origin = Z_LOCALITY_REMOTE;
#endif
  }

  const auto & qos = entity_->topic_info()->qos_;
  if (qos.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL) {
    using AdvancedSubscriberOptions = zenoh::ext::SessionExt::AdvancedSubscriberOptions;
    using RecoveryOptions = AdvancedSubscriberOptions::RecoveryOptions;
    auto adv_sub_opts = AdvancedSubscriberOptions::create_default();
    adv_sub_opts.subscriber_options = base_sub_opts;
    adv_sub_opts.subscriber_detection = true;
    adv_sub_opts.query_timeout_ms = std::numeric_limits<uint64_t>::max();
    adv_sub_opts.history = AdvancedSubscriberOptions::HistoryOptions::create_default();
    adv_sub_opts.history->detect_late_publishers = true;
    adv_sub_opts.history->max_samples = qos.depth;
    if (qos.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE) {
      adv_sub_opts.recovery = AdvancedSubscriberOptions::RecoveryOptions{};
      adv_sub_opts.recovery->last_sample_miss_detection = RecoveryOptions::Heartbeat{};
    }
    auto adv_sub = sess_->ext().declare_advanced_subscriber(
      sub_ke,
      std::move(on_sample),
      zenoh::closures::none,
      std::move(adv_sub_opts),
      &result);
    if (result == Z_OK) {
      sub_.emplace<zenoh::ext::AdvancedSubscriber<void>>(std::move(adv_sub));
    }
  } else {
    auto plain_sub = sess_->declare_subscriber(
      sub_ke,
      std::move(on_sample),
      zenoh::closures::none,
      std::move(base_sub_opts),
      &result);
    if (result == Z_OK) {
      sub_.emplace<zenoh::Subscriber<void>>(std::move(plain_sub));
    }
  }
  if (result != Z_OK) {
    RMW_SET_ERROR_MSG("unable to create zenoh subscription");
    return false;
  }

  token_ = sess_->liveliness_declare_token(
    zenoh::KeyExpr(entity_->liveliness_keyexpr()),
    zenoh::Session::LivelinessDeclarationOptions::create_default(),
    &result);
  if (result != Z_OK) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Unable to create liveliness token for the subscription.");
    return false;
  }

  initialized_ = true;
  return true;
}

///=============================================================================
std::size_t SubscriptionData::gid_hash() const
{
  return entity_->gid_hash();
}

///=============================================================================
const liveliness::TopicInfo & SubscriptionData::topic_info() const
{
  return entity_->topic_info().value();
}

///=============================================================================
bool SubscriptionData::liveliness_is_valid() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !is_shutdown_;
}

///=============================================================================
std::shared_ptr<EventsManager> SubscriptionData::events_mgr() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (events_mgr_ == nullptr) {
    events_mgr_ = std::make_shared<EventsManager>();
    if (pending_message_lost_ > 0) {
      const int32_t clamped = static_cast<int32_t>(std::min<int64_t>(
          pending_message_lost_, std::numeric_limits<int32_t>::max()));
      events_mgr_->update_event_status(ZENOH_EVENT_MESSAGE_LOST, clamped);
      pending_message_lost_ = 0;
    }
  }
  return events_mgr_;
}

///=============================================================================
SubscriptionData::~SubscriptionData()
{
  const rmw_ret_t ret = this->shutdown();
  if (ret != RMW_RET_OK) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Error destructing subscription /%s.",
      entity_->topic_info().value().name_.c_str());
  }
  std::lock_guard<std::mutex> lock(loan_mutex_);
  for (auto & slot : loaned_inline_) {
    if (slot.has_value()) {
      if (slot->heap != nullptr) {
        ::operator delete(slot->heap, std::align_val_t(8));
      }
      slot.reset();
    }
  }
  for (auto & [_, entry] : loaned_overflow_) {
    if (entry.heap != nullptr) {
      ::operator delete(entry.heap, std::align_val_t(8));
    }
  }
  loaned_overflow_.clear();
}

///=============================================================================
rmw_ret_t SubscriptionData::shutdown()
{
  rmw_ret_t ret = RMW_RET_OK;
  std::shared_ptr<zenoh::Session> sess;
  SubVariant sub;
  std::optional<zenoh::LivelinessToken> token;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_ || !initialized_) {
      return ret;
    }
    is_shutdown_ = true;
    initialized_ = false;
    has_data_.store(false, std::memory_order_release);
    token = std::move(token_);
    token_.reset();
    sub = std::move(sub_);
    sub_.emplace<std::monostate>();
    sess = std::move(sess_);
  }

  graph_cache_->remove_qos_event_callbacks(entity_->gid_hash());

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

  if (auto * plain_sub = std::get_if<zenoh::Subscriber<void>>(&sub)) {
    std::move(*plain_sub).undeclare(&result);
    if (result != Z_OK) {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "Unable to undeclare the subscriber for topic '%s'",
        entity_->topic_info().value().name_.c_str());
      ret = RMW_RET_ERROR;
    }
  } else if (auto * adv_sub = std::get_if<zenoh::ext::AdvancedSubscriber<void>>(&sub)) {
    std::move(*adv_sub).undeclare(&result);
    if (result != Z_OK) {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "Unable to undeclare the subscriber for topic '%s'",
        entity_->topic_info().value().name_.c_str());
      ret = RMW_RET_ERROR;
    }
  }

  return ret;
}

///=============================================================================
bool SubscriptionData::is_shutdown() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return is_shutdown_;
}

///=============================================================================
bool SubscriptionData::queue_has_data_and_attach_condition_if_not(
  rmw_wait_set_data_t * wait_set_data)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!is_shutdown_ && !message_queue_.empty()) {
    return true;
  }

  wait_set_data_.insert(wait_set_data);
  return false;
}

///=============================================================================
bool SubscriptionData::detach_condition_and_queue_is_empty(rmw_wait_set_data_t * wait_set_data)
{
  std::lock_guard<std::mutex> lock(mutex_);
  wait_set_data_.erase(wait_set_data);
  return is_shutdown_ || message_queue_.empty();
}

///=============================================================================
void SubscriptionData::fill_message_info(
  const Message & msg_data,
  rmw_message_info_t * message_info)
{
  if (message_info == nullptr) {
    return;
  }
  message_info->source_timestamp = msg_data.attachment.source_timestamp();
  message_info->received_timestamp = msg_data.recv_timestamp;
  message_info->publication_sequence_number = msg_data.attachment.sequence_number();
  message_info->reception_sequence_number =
    reception_sn_.fetch_add(1, std::memory_order_relaxed);
  message_info->publisher_gid.implementation_identifier = rmw_zenoh_cpp::rmw_zenoh_identifier;
  std::memcpy(
    message_info->publisher_gid.data,
    msg_data.attachment.gid().data(),
    16);
  message_info->from_intra_process = false;
}

///=============================================================================
rmw_ret_t SubscriptionData::deserialize_message(
  const Message & msg_data,
  void * ros_message,
  rmw_message_info_t * message_info)
{
  const auto [payload_ptr, payload_size] =
    msg_data.payload.data_and_size(thread_local_deser_scratch());
  if (payload_ptr == nullptr || payload_size == 0) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp",
      "SubscriptionData not able to get slice data");
    return RMW_RET_ERROR;
  }
  eprosima::fastcdr::FastBuffer fastbuffer(
    reinterpret_cast<char *>(const_cast<uint8_t *>(payload_ptr)),
    payload_size);
  rmw_zenoh_cpp::Cdr deser(fastbuffer);
  if (!type_support_->deserialize_ros_message(
      deser.get_cdr(),
      ros_message,
      type_support_impl_))
  {
    RMW_SET_ERROR_MSG("could not deserialize ROS message");
    return RMW_RET_ERROR;
  }
  fill_message_info(msg_data, message_info);
  return RMW_RET_OK;
}

///=============================================================================
rmw_ret_t SubscriptionData::take_one_message(
  void * ros_message,
  rmw_message_info_t * message_info,
  bool * taken)
{
  *taken = false;
  if (!has_data_.load(std::memory_order_acquire)) {
    return RMW_RET_OK;
  }

  std::optional<Message> msg_data;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_ || message_queue_.empty()) {
      return RMW_RET_OK;
    }
    msg_data.emplace(message_queue_.pop_front());
    if (message_queue_.empty()) {
      has_data_.store(false, std::memory_order_release);
    }
  }

  rmw_ret_t ret = deserialize_message(*msg_data, ros_message, message_info);
  if (ret == RMW_RET_OK) {
    *taken = true;
  }
  return ret;
}

///=============================================================================
rmw_ret_t SubscriptionData::take_sequence(
  size_t count,
  rmw_message_sequence_t * message_sequence,
  rmw_message_info_sequence_t * message_info_sequence,
  size_t * taken)
{
  *taken = 0;
  if (!has_data_.load(std::memory_order_acquire)) {
    return RMW_RET_OK;
  }

  constexpr size_t kInlineBatch = 32;
  std::array<std::optional<Message>, kInlineBatch> inline_batch;
  std::vector<Message> heap_batch;
  size_t to_take = 0;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_ || message_queue_.empty()) {
      return RMW_RET_OK;
    }
    to_take = std::min(count, message_queue_.size());
    if (to_take <= kInlineBatch) {
      for (size_t i = 0; i < to_take; ++i) {
        inline_batch[i].emplace(message_queue_.pop_front());
      }
    } else {
      heap_batch.reserve(to_take);
      for (size_t i = 0; i < to_take; ++i) {
        heap_batch.emplace_back(message_queue_.pop_front());
      }
    }
    if (message_queue_.empty()) {
      has_data_.store(false, std::memory_order_release);
    }
  }

  rmw_ret_t ret = RMW_RET_OK;
  const bool use_inline = (to_take <= kInlineBatch);
  for (size_t i = 0; i < to_take; ++i) {
    // Release each frame's payload as soon as it has been deserialized.
    Message msg = use_inline ? std::move(*inline_batch[i]) : std::move(heap_batch[i]);
    ret = deserialize_message(msg, message_sequence->data[i], &message_info_sequence->data[i]);
    if (ret != RMW_RET_OK) {
      if (i + 1 < to_take) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!is_shutdown_) {
          for (size_t j = to_take; j-- > i + 1; ) {
            message_queue_.push_front_if_room(
              use_inline ? std::move(*inline_batch[j]) : std::move(heap_batch[j]));
          }
          if (!message_queue_.empty()) {
            has_data_.store(true, std::memory_order_release);
          }
        }
      }
      break;
    }
    ++(*taken);
  }
  return ret;
}

///=============================================================================
rmw_ret_t SubscriptionData::take_serialized_message(
  rmw_serialized_message_t * serialized_message,
  bool * taken,
  rmw_message_info_t * message_info)
{
  *taken = false;
  if (!has_data_.load(std::memory_order_acquire)) {
    return RMW_RET_OK;
  }

  std::optional<Message> msg_data;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_ || message_queue_.empty()) {
      return RMW_RET_OK;
    }
    msg_data.emplace(message_queue_.pop_front());
    if (message_queue_.empty()) {
      has_data_.store(false, std::memory_order_release);
    }
  }

  const size_t payload_size = msg_data->payload.size();
  if (payload_size == 0) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp",
      "SubscriptionData not able to get slice data");
    return RMW_RET_ERROR;
  }
  if (serialized_message->buffer_capacity < payload_size) {
    rmw_ret_t ret = rmw_serialized_message_resize(serialized_message, payload_size);
    if (ret != RMW_RET_OK) {
      return ret;
    }
  }
  serialized_message->buffer_length = payload_size;
  msg_data->payload.copy_to(serialized_message->buffer, payload_size);

  *taken = true;
  fill_message_info(*msg_data, message_info);
  return RMW_RET_OK;
}

///=============================================================================
bool SubscriptionData::can_loan_messages() const noexcept
{
  return type_support_ != nullptr && type_support_->is_plain();
}

///=============================================================================
void SubscriptionData::store_loaned(LoanedMessageEntry && entry)
{
  std::lock_guard<std::mutex> lock(loan_mutex_);
  for (auto & slot : loaned_inline_) {
    if (!slot.has_value()) {
      slot.emplace(std::move(entry));
      return;
    }
  }
  void * key = entry.ptr;
  loaned_overflow_.emplace(key, std::move(entry));
}

///=============================================================================
std::optional<SubscriptionData::LoanedMessageEntry> SubscriptionData::take_loaned(void * ptr)
{
  std::lock_guard<std::mutex> lock(loan_mutex_);
  for (auto & slot : loaned_inline_) {
    if (slot.has_value() && slot->ptr == ptr) {
      LoanedMessageEntry entry = std::move(*slot);
      slot.reset();
      return entry;
    }
  }
  auto it = loaned_overflow_.find(ptr);
  if (it == loaned_overflow_.end()) {
    return std::nullopt;
  }
  LoanedMessageEntry entry = std::move(it->second);
  loaned_overflow_.erase(it);
  return entry;
}

///=============================================================================
rmw_ret_t SubscriptionData::take_loaned_message(
  void ** loaned_message,
  bool * taken,
  rmw_message_info_t * message_info)
{
  *taken = false;
  if (!can_loan_messages()) {
    return RMW_RET_UNSUPPORTED;
  }
  if (!has_data_.load(std::memory_order_acquire)) {
    return RMW_RET_OK;
  }

  std::optional<Message> msg_data;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_ || message_queue_.empty()) {
      return RMW_RET_OK;
    }
    msg_data.emplace(message_queue_.pop_front());
    if (message_queue_.empty()) {
      has_data_.store(false, std::memory_order_release);
    }
  }

  const size_t padded_size = type_support_->padded_plain_data_size();
  const zenoh::Bytes & bytes = msg_data->payload.bytes();
  void * zero_copy_ptr = nullptr;

  ::z_bytes_slice_iterator_t it = ::z_bytes_get_slice_iterator(
    zenoh::interop::as_loaned_c_ptr(bytes));
  ::z_view_slice_t s0;
  ::z_view_slice_t s1;
  ::z_view_slice_t s2;
  if (::z_bytes_slice_iterator_next(&it, &s0)) {
    const uint8_t * d0 = ::z_slice_data(::z_loan(s0));
    const size_t l0 = ::z_slice_len(::z_loan(s0));
    if (::z_bytes_slice_iterator_next(&it, &s1)) {
      if (!::z_bytes_slice_iterator_next(&it, &s2)) {
        const uint8_t * d1 = ::z_slice_data(::z_loan(s1));
        const size_t l1 = ::z_slice_len(::z_loan(s1));
        if (l0 == 4 && is_native_cdr_header(d0, l0) &&
          l1 >= padded_size && (reinterpret_cast<uintptr_t>(d1) % 8u) == 0u)
        {
          zero_copy_ptr = const_cast<uint8_t *>(d1);
        }
      }
    } else {
      if (l0 >= 4 + padded_size && is_native_cdr_header(d0, l0) &&
        (reinterpret_cast<uintptr_t>(d0 + 4) % 8u) == 0u)
      {
        zero_copy_ptr = const_cast<uint8_t *>(d0 + 4);
      }
    }
  }

  LoanedMessageEntry entry;
  if (zero_copy_ptr != nullptr) {
    entry.ptr = zero_copy_ptr;
    fill_message_info(*msg_data, message_info);
    entry.msg = std::move(msg_data);
  } else {
    auto * heap = static_cast<uint8_t *>(
      ::operator new(padded_size, std::align_val_t(8), std::nothrow));
    if (heap == nullptr) {
      RMW_SET_ERROR_MSG("failed to allocate loaned message buffer");
      return RMW_RET_BAD_ALLOC;
    }
    std::memset(heap, 0, padded_size);
    rmw_ret_t ret = deserialize_message(*msg_data, heap, message_info);
    if (ret != RMW_RET_OK) {
      ::operator delete(heap, std::align_val_t(8));
      return ret;
    }
    entry.ptr = heap;
    entry.heap = heap;
  }

  void * out_ptr = entry.ptr;
  store_loaned(std::move(entry));
  *loaned_message = out_ptr;
  *taken = true;
  return RMW_RET_OK;
}

///=============================================================================
rmw_ret_t SubscriptionData::return_loaned_message(void * loaned_message)
{
  if (!can_loan_messages()) {
    return RMW_RET_UNSUPPORTED;
  }
  auto entry = take_loaned(loaned_message);
  if (!entry.has_value()) {
    RMW_SET_ERROR_MSG("loaned message pointer does not belong to this subscription");
    return RMW_RET_ERROR;
  }
  if (entry->heap != nullptr) {
    ::operator delete(entry->heap, std::align_val_t(8));
  }
  // entry->msg drops here outside loan_mutex_, releasing ZShm/ZBytes.
  return RMW_RET_OK;
}

///=============================================================================
void SubscriptionData::add_new_message(
  SubscriptionData::Message && msg, std::string_view topic_name)
{
  const int64_t seq_num = msg.attachment.sequence_number();
  const size_t gid_hash = hash_gid(msg.attachment.gid());

  // Declared before lock so evicted payload/SHM is destroyed after mutex_ is released.
  std::optional<Message> evicted;
  std::shared_ptr<EventsManager> events_mgr_to_notify;
  int32_t lost_to_notify = 0;

  std::unique_lock<std::mutex> lock(mutex_);
  if (is_shutdown_) {
    return;
  }

  // Monotonic sequence tracking per publisher (ignores out-of-order older packets
  // instead of falsely double-counting losses with std::abs).
  bool has_prev = false;
  int64_t prev_seq = 0;
  if (last_known_published_msg_.empty()) {
    if (!has_last_pub_) {
      has_last_pub_ = true;
      last_pub_gid_hash_ = gid_hash;
      last_pub_seq_ = seq_num;
    } else if (last_pub_gid_hash_ == gid_hash) {
      has_prev = true;
      prev_seq = last_pub_seq_;
      if (seq_num > last_pub_seq_) {
        last_pub_seq_ = seq_num;
      }
    } else {
      last_known_published_msg_.emplace(last_pub_gid_hash_, last_pub_seq_);
      last_known_published_msg_.emplace(gid_hash, seq_num);
      tracked_pub_order_.emplace();
      tracked_pub_order_->push_back(last_pub_gid_hash_);
      tracked_pub_order_->push_back(gid_hash);
    }
  } else {
    auto [it, inserted] = last_known_published_msg_.emplace(gid_hash, seq_num);
    if (!inserted) {
      has_prev = true;
      prev_seq = it->second;
      if (seq_num > it->second) {
        it->second = seq_num;
      }
    } else {
      if (!tracked_pub_order_.has_value()) {
        tracked_pub_order_.emplace();
      }
      tracked_pub_order_->push_back(gid_hash);
      while (last_known_published_msg_.size() > kMaxTrackedPublishers &&
        !tracked_pub_order_->empty())
      {
        const size_t oldest = tracked_pub_order_->front();
        tracked_pub_order_->pop_front();
        if (oldest != gid_hash) {
          last_known_published_msg_.erase(oldest);
        }
      }
    }
  }

  if (has_prev && seq_num > prev_seq &&
    static_cast<uint64_t>(seq_num) - static_cast<uint64_t>(prev_seq) > 1u)
  {
    const uint64_t gap = static_cast<uint64_t>(seq_num) - static_cast<uint64_t>(prev_seq) - 1u;
    const int32_t num_msg_lost = static_cast<int32_t>(std::min<uint64_t>(
        gap, static_cast<uint64_t>(std::numeric_limits<int32_t>::max())));
    if (events_mgr_ != nullptr) {
      events_mgr_to_notify = events_mgr_;
      lost_to_notify = num_msg_lost;
    } else if (pending_message_lost_ <= std::numeric_limits<int64_t>::max() - num_msg_lost) {
      pending_message_lost_ += num_msg_lost;
    }
  }

  if (message_queue_.push_back(std::move(msg), evicted)) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp",
      "Message queue depth of %zu reached, discarding oldest message "
      "for subscription for %.*s",
      message_queue_.max_depth(),
      static_cast<int>(topic_name.size()),
      topic_name.data());
  }
  has_data_.store(true, std::memory_order_release);

  wait_set_data_.notify_all();
  lock.unlock();

  // Return a displaced KEEP_LAST frame before invoking potentially slow callbacks.
  evicted.reset();
  if (events_mgr_to_notify != nullptr) {
    events_mgr_to_notify->update_event_status(ZENOH_EVENT_MESSAGE_LOST, lost_to_notify);
  }
  data_callback_mgr_.trigger_callback();
}

//==============================================================================
void SubscriptionData::set_on_new_message_callback(
  rmw_event_callback_t callback,
  const void * user_data)
{
  data_callback_mgr_.set_callback(user_data, std::move(callback));
}

//==============================================================================
std::shared_ptr<GraphCache> SubscriptionData::graph_cache() const
{
  return graph_cache_;
}

}  // namespace rmw_zenoh_cpp
