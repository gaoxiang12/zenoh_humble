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

#include "rmw_service_data.hpp"

#include <fastcdr/FastBuffer.h>

#include <array>
#include <cinttypes>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include <zenoh.hxx>

#include "attachment_helpers.hpp"
#include "cdr.hpp"
#include "logging_macros.hpp"
#include "qos.hpp"
#include "rmw_context_impl_s.hpp"
#include "zenoh_config.hpp"

#include "rcpputils/scope_exit.hpp"

#include "rmw/error_handling.h"
#include "rmw/impl/cpp/macros.hpp"

namespace rmw_zenoh_cpp
{
///=============================================================================
std::shared_ptr<ServiceData> ServiceData::make(
  std::shared_ptr<zenoh::Session> session,
  const rmw_node_t * const node,
  const rmw_service_t * rmw_service,
  liveliness::NodeInfo node_info,
  std::size_t node_id,
  std::size_t service_id,
  const std::string & service_name,
  const rosidl_service_type_support_t * type_support,
  const rmw_qos_profile_t * qos_profile)
{
  rmw_qos_profile_t adapted_qos_profile = *qos_profile;
  rmw_ret_t ret = QoS::get().best_available_qos(
    nullptr, nullptr, &adapted_qos_profile, nullptr);
  if (RMW_RET_OK != ret) {
    RMW_SET_ERROR_MSG("Failed to obtain adapted_qos_profile.");
    return nullptr;
  }

  auto service_members = static_cast<const service_type_support_callbacks_t *>(type_support->data);
  auto request_members = static_cast<const message_type_support_callbacks_t *>(
    service_members->request_members_->data);
  auto response_members = static_cast<const message_type_support_callbacks_t *>(
    service_members->response_members_->data);
  auto request_type_support = std::make_unique<RequestTypeSupport>(service_members);
  auto response_type_support = std::make_unique<ResponseTypeSupport>(service_members);

  std::string service_type = response_type_support->get_name();
  size_t suffix_substring_position = service_type.rfind("Response_");
  if (std::string::npos != suffix_substring_position) {
    service_type = service_type.substr(0, suffix_substring_position);
  } else {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Unexpected type %s for service %s. Report this bug",
      service_type.c_str(), service_name.c_str());
    return nullptr;
  }

  const char * type_hash_c_str = "TypeHashNotSupported";

  std::size_t domain_id = node_info.domain_id_;
  auto entity = liveliness::Entity::make(
    session->get_zid(),
    std::to_string(node_id),
    std::to_string(service_id),
    liveliness::EntityType::Service,
    std::move(node_info),
    liveliness::TopicInfo{
      std::move(domain_id),
      service_name,
      std::move(service_type),
      type_hash_c_str,
      std::move(adapted_qos_profile)}
  );
  if (entity == nullptr) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Unable to generate keyexpr for liveliness token for the service %s.",
      service_name.c_str());
    return nullptr;
  }

  zenoh::ZResult result = Z_OK;
  auto keyexpr = zenoh::KeyExpr(entity->topic_info()->topic_keyexpr_, true, &result);
  if (result != Z_OK) {
    RMW_SET_ERROR_MSG("unable to create zenoh keyexpr.");
    return nullptr;
  }

  auto service_data = std::make_shared<ServiceData>(
    PassKey{},
    node,
    rmw_service,
    std::move(entity),
    session,
    std::move(keyexpr),
    request_members,
    response_members,
    std::move(request_type_support),
    std::move(response_type_support));

  zenoh::Session::QueryableOptions qable_options =
    zenoh::Session::QueryableOptions::create_default();
  qable_options.complete = true;

  std::weak_ptr<rmw_zenoh_cpp::ServiceData> data_wp = service_data;
  service_data->qable_ = session->declare_queryable(
    service_data->keyexpr_,
    [data_wp](const zenoh::Query & query) {
      auto srv_data = data_wp.lock();
      if (srv_data == nullptr) {
        const std::string_view ke = query.get_keyexpr().as_string_view();
        RMW_ZENOH_LOG_ERROR_NAMED(
          "rmw_zenoh_cpp",
          "Unable to obtain ServiceData from data for %.*s.",
          static_cast<int>(ke.size()), ke.data());
        return;
      }

      srv_data->add_new_query(ZenohQuery(query, get_system_time_in_ns()));
    },
    zenoh::closures::none,
    std::move(qable_options),
    &result);
  if (result != Z_OK) {
    RMW_SET_ERROR_MSG("unable to create zenoh queryable");
    return nullptr;
  }

  service_data->token_ = session->liveliness_declare_token(
    zenoh::KeyExpr(service_data->entity_->liveliness_keyexpr()),
    zenoh::Session::LivelinessDeclarationOptions::create_default(),
    &result);
  if (result != Z_OK) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Unable to create liveliness token for the service.");
    return nullptr;
  }

  return service_data;
}

///=============================================================================
ServiceData::ServiceData(
  PassKey,
  const rmw_node_t * rmw_node,
  const rmw_service_t * rmw_service,
  std::shared_ptr<liveliness::Entity> entity,
  std::shared_ptr<zenoh::Session> session,
  zenoh::KeyExpr keyexpr,
  const void * request_type_support_impl,
  const void * response_type_support_impl,
  std::unique_ptr<RequestTypeSupport> request_type_support,
  std::unique_ptr<ResponseTypeSupport> response_type_support)
: rmw_node_(rmw_node),
  rmw_service_(rmw_service),
  entity_(std::move(entity)),
  sess_(std::move(session)),
  keyexpr_(std::move(keyexpr)),
  request_type_support_impl_(request_type_support_impl),
  response_type_support_impl_(response_type_support_impl),
  request_type_support_(std::move(request_type_support)),
  response_type_support_(std::move(response_type_support)),
  is_express_(zenoh_enable_express()),
  query_queue_(
    entity_->topic_info()->qos_.history == RMW_QOS_POLICY_HISTORY_KEEP_ALL,
    entity_->topic_info()->qos_.depth),
  is_shutdown_(false)
{
  if (rmw_node_ != nullptr && rmw_node_->context != nullptr &&
    rmw_node_->context->impl != nullptr)
  {
    auto * context_impl = static_cast<rmw_context_impl_s *>(rmw_node_->context->impl);
    shm_ = context_impl->shm();
    shm_rpc_enabled_ = (shm_ != nullptr) && zenoh_enable_shm_rpc();
    buffer_pool_ = context_impl->serialization_buffer_pool();
  }
}

///=============================================================================
bool ServiceData::insert_in_flight(size_t gid_hash, int64_t seq, ZenohQuery && query)
{
  InlineQuerySlot * free_slot = nullptr;
  for (auto & slot : inline_queries_) {
    if (slot.query.has_value()) {
      if (slot.gid_hash == gid_hash && slot.seq == seq) {
        return false;
      }
    } else if (free_slot == nullptr) {
      free_slot = &slot;
    }
  }
  const RequestKey key{gid_hash, seq};
  if (!overflow_queries_.empty() && overflow_queries_.find(key) != overflow_queries_.end()) {
    return false;
  }
  if (free_slot != nullptr) {
    free_slot->gid_hash = gid_hash;
    free_slot->seq = seq;
    free_slot->query.emplace(std::move(query));
    return true;
  }
  return overflow_queries_.try_emplace(key, std::move(query)).second;
}

///=============================================================================
bool ServiceData::take_in_flight(
  size_t gid_hash, int64_t seq, std::optional<ZenohQuery> & out)
{
  for (auto & slot : inline_queries_) {
    if (slot.query.has_value() && slot.gid_hash == gid_hash && slot.seq == seq) {
      out.emplace(std::move(*slot.query));
      slot.query.reset();
      return true;
    }
  }
  if (overflow_queries_.empty()) {
    return false;
  }
  auto it = overflow_queries_.find(RequestKey{gid_hash, seq});
  if (it == overflow_queries_.end()) {
    return false;
  }
  out.emplace(std::move(it->second));
  overflow_queries_.erase(it);
  return true;
}

///=============================================================================
std::optional<zenoh::ZShmMut> ServiceData::try_allocate_shm(size_t size)
{
  if (!shm_rpc_enabled_ || shm_ == nullptr || size == 0 || size < shm_->msgsize_threshold) {
    return std::nullopt;
  }
  if (shm_->has_cached_provider()) {
    return shm_->allocate_cached(size);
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
  return shm_->allocate(*local_sess, size);
}

///=============================================================================
const liveliness::TopicInfo & ServiceData::topic_info() const
{
  return entity_->topic_info().value();
}

///=============================================================================
bool ServiceData::liveliness_is_valid() const
{
  return !is_shutdown_.load(std::memory_order_acquire);
}

///=============================================================================
void ServiceData::add_new_query(ZenohQuery && query)
{
  std::optional<ZenohQuery> evicted;
  std::unique_lock<std::mutex> lock(mutex_);
  if (is_shutdown_.load(std::memory_order_acquire)) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp",
      "Request from client will be ignored since the service is shutdown.");
    return;
  }
  const rmw_qos_profile_t & adapted_qos_profile = entity_->topic_info().value().qos_;
  if (query_queue_.push_back(std::move(query), evicted)) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Query queue depth of %zu reached, discarding oldest Query "
      "for service '%s'",
      adapted_qos_profile.depth,
      entity_->topic_info().value().name_.c_str());
  }
  has_data_.store(true, std::memory_order_release);

  wait_set_data_.notify_all();
  lock.unlock();
  data_callback_mgr_.trigger_callback();
}

///=============================================================================
rmw_ret_t ServiceData::take_request(
  rmw_service_info_t * request_header,
  void * ros_request,
  bool * taken)
{
  *taken = false;
  if (!has_data_.load(std::memory_order_acquire)) {
    return RMW_RET_OK;
  }

  std::optional<ZenohQuery> query;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_.load(std::memory_order_acquire) || query_queue_.empty()) {
      return RMW_RET_OK;
    }
    query_queue_.pop_front(query);
    if (query_queue_.empty()) {
      has_data_.store(false, std::memory_order_release);
    }
  }

  const zenoh::Query & loaned_query = query->get_query();

  // Validate and parse attachment before deserializing the payload.
  auto raw_attachment = loaned_query.get_attachment();
  if (!raw_attachment.has_value()) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp",
      "ServiceData take_request attachment is empty");
    return RMW_RET_ERROR;
  }
  AttachmentData attachment;
  if (!AttachmentData::try_parse(raw_attachment.value().get(), attachment)) {
    RMW_SET_ERROR_MSG("Invalid attachment in service request");
    return RMW_RET_ERROR;
  }
  if (attachment.sequence_number() < 0) {
    RMW_SET_ERROR_MSG("Failed to get sequence_number from client call attachment");
    return RMW_RET_ERROR;
  }
  if (attachment.source_timestamp() < 0) {
    RMW_SET_ERROR_MSG("Failed to get source_timestamp from client call attachment");
    return RMW_RET_ERROR;
  }

  auto payload = loaned_query.get_payload();
  if (!payload.has_value()) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp",
      "ServiceData take_request payload is empty");
    return RMW_RET_ERROR;
  }

  const auto [payload_ptr, payload_size] = borrowed_payload_view(
    payload.value().get(), thread_local_deser_scratch());
  if (payload_ptr == nullptr || payload_size == 0) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp",
      "ServiceData not able to get slice data");
    return RMW_RET_ERROR;
  }
  eprosima::fastcdr::FastBuffer fastbuffer(
    reinterpret_cast<char *>(const_cast<uint8_t *>(payload_ptr)), payload_size);
  Cdr deser(fastbuffer);
  if (!request_type_support_->deserialize_ros_message(
      deser.get_cdr(),
      ros_request,
      request_type_support_impl_))
  {
    RMW_SET_ERROR_MSG("could not deserialize ROS message");
    return RMW_RET_ERROR;
  }

  request_header->request_id.sequence_number = attachment.sequence_number();
  std::memcpy(request_header->request_id.writer_guid, attachment.gid().data(), 16);
  request_header->source_timestamp = attachment.source_timestamp();
  request_header->received_timestamp = query->get_received_timestamp();

  const size_t hash = rmw_zenoh_cpp::hash_gid(attachment.gid());
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_.load(std::memory_order_acquire)) {
      return RMW_RET_OK;
    }
    if (!insert_in_flight(hash, attachment.sequence_number(), std::move(*query))) {
      RMW_SET_ERROR_MSG("duplicate sequence number in the map");
      return RMW_RET_ERROR;
    }
  }
  *taken = true;
  return RMW_RET_OK;
}

///=============================================================================
rmw_ret_t ServiceData::send_response(
  rmw_request_id_t * request_id,
  void * ros_response)
{
  if (is_shutdown_.load(std::memory_order_acquire)) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp",
      "Unable to send response as the service is shutdown.");
    return RMW_RET_OK;
  }

  std::array<uint8_t, 16> writer_guid;
  std::memcpy(writer_guid.data(), request_id->writer_guid, 16);
  const size_t hash = hash_gid(writer_guid);

  std::optional<ZenohQuery> query;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_.load(std::memory_order_acquire)) {
      return RMW_RET_OK;
    }
    if (!take_in_flight(hash, request_id->sequence_number, query)) {
      return RMW_RET_OK;
    }
  }
  if (!query.has_value()) {
    return RMW_RET_OK;
  }

  rcutils_allocator_t * allocator = &(rmw_node_->context->options.allocator);
  const size_t exact_data_length = response_type_support_->get_estimated_serialized_size(
    ros_response, response_type_support_impl_);

  std::optional<zenoh::ZShmMut> shm_buf = try_allocate_shm(exact_data_length);
  zenoh::Bytes payload;

  if (!shm_buf.has_value() && exact_data_length <= kSmallMessageStackThreshold) {
    alignas(8) uint8_t stack_buf[kSmallMessageStackThreshold];
    eprosima::fastcdr::FastBuffer fastbuffer(
      reinterpret_cast<char *>(stack_buf), exact_data_length);
    rmw_zenoh_cpp::Cdr ser(fastbuffer);
    if (!response_type_support_->serialize_ros_message(
        ros_response, ser.get_cdr(), response_type_support_impl_))
    {
      return RMW_RET_ERROR;
    }
    payload = make_zbytes_copy(stack_buf, ser.get_serialized_data_length());
  } else {
    uint8_t * response_bytes = nullptr;
    size_t buf_length = exact_data_length;
    std::optional<BufferPool::Buffer> pool_buf;
    if (shm_buf.has_value()) {
      response_bytes = reinterpret_cast<uint8_t *>(shm_buf->data());
      buf_length = shm_buf->len();
    } else {
      if (buffer_pool_ != nullptr) {
        pool_buf = buffer_pool_->allocate(exact_data_length);
      }
      if (pool_buf.has_value() && pool_buf->data != nullptr) {
        response_bytes = pool_buf->data;
      } else {
        response_bytes = static_cast<uint8_t *>(allocator->allocate(
            exact_data_length, allocator->state));
        if (response_bytes == nullptr) {
          RMW_SET_ERROR_MSG("failed to allocate response message bytes");
          return RMW_RET_ERROR;
        }
      }
    }
    auto free_response_bytes = rcpputils::make_scope_exit(
      [response_bytes, allocator, &shm_buf, &pool_buf, & buffer_pool = buffer_pool_]() {
        if (shm_buf.has_value()) {
          return;
        }
        if (pool_buf.has_value() && pool_buf->data != nullptr && buffer_pool != nullptr) {
          buffer_pool->deallocate(*pool_buf);
          return;
        }
        allocator->deallocate(response_bytes, allocator->state);
      });

    eprosima::fastcdr::FastBuffer fastbuffer(
      reinterpret_cast<char *>(response_bytes), buf_length);
    rmw_zenoh_cpp::Cdr ser(fastbuffer);
    if (!response_type_support_->serialize_ros_message(
        ros_response, ser.get_cdr(), response_type_support_impl_))
    {
      return RMW_RET_ERROR;
    }
    const size_t data_length = ser.get_serialized_data_length();
    if (shm_buf.has_value()) {
      if (data_length < shm_buf->len()) {
        std::memset(response_bytes + data_length, 0, shm_buf->len() - data_length);
      }
      payload = zenoh::Bytes(std::move(*shm_buf));
    } else if (pool_buf.has_value() && pool_buf->data != nullptr) {
      payload = buffer_pool_->make_zbytes(*pool_buf, data_length);
    } else {
      payload = make_zbytes_from_allocator(response_bytes, data_length, allocator);
    }
    free_response_bytes.cancel();
  }

  const zenoh::Query & loaned_query = query->get_query();
  zenoh::Query::ReplyOptions options = zenoh::Query::ReplyOptions::create_default();
  options.is_express = is_express_;
  const int64_t source_timestamp = rmw_zenoh_cpp::get_system_time_in_ns();
  options.attachment = rmw_zenoh_cpp::AttachmentData(
    request_id->sequence_number, source_timestamp, writer_guid).serialize_to_zbytes();

  zenoh::ZResult result = Z_OK;
  loaned_query.reply(keyexpr_, std::move(payload), std::move(options), &result);
  if (result != Z_OK) {
    RMW_SET_ERROR_MSG("unable to reply");
    return RMW_RET_ERROR;
  }

  return RMW_RET_OK;
}

///=============================================================================
ServiceData::~ServiceData()
{
  const rmw_ret_t ret = this->shutdown();
  if (ret != RMW_RET_OK) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Error destructing service /%s.",
      entity_->topic_info().value().name_.c_str());
  }
}

//==============================================================================
void ServiceData::set_on_new_request_callback(
  rmw_event_callback_t callback,
  const void * user_data)
{
  data_callback_mgr_.set_callback(user_data, std::move(callback));
}

///=============================================================================
bool ServiceData::queue_has_data_and_attach_condition_if_not(
  rmw_wait_set_data_t * wait_set_data)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!is_shutdown_.load(std::memory_order_acquire) && !query_queue_.empty()) {
    return true;
  }
  wait_set_data_.insert(wait_set_data);
  return false;
}

///=============================================================================
bool ServiceData::detach_condition_and_queue_is_empty(rmw_wait_set_data_t * wait_set_data)
{
  std::lock_guard<std::mutex> lock(mutex_);
  wait_set_data_.erase(wait_set_data);
  return is_shutdown_.load(std::memory_order_acquire) || query_queue_.empty();
}

///=============================================================================
rmw_ret_t ServiceData::shutdown()
{
  rmw_ret_t ret = RMW_RET_OK;
  std::optional<zenoh::LivelinessToken> token;
  std::optional<zenoh::Queryable<void>> qable;
  std::shared_ptr<zenoh::Session> sess;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    bool expected = false;
    if (!is_shutdown_.compare_exchange_strong(
        expected, true, std::memory_order_acq_rel, std::memory_order_relaxed))
    {
      return ret;
    }
    has_data_.store(false, std::memory_order_release);
    token = std::move(token_);
    token_.reset();
    qable = std::move(qable_);
    qable_.reset();
    sess = std::move(sess_);
  }

  if (token.has_value()) {
    zenoh::ZResult result = Z_OK;
    std::move(token).value().undeclare(&result);
    if (result != Z_OK) {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "Unable to undeclare the liveliness token");
      ret = RMW_RET_ERROR;
    }
  }

  if (qable.has_value()) {
    zenoh::ZResult result = Z_OK;
    std::move(qable).value().undeclare(&result);
    if (result != Z_OK) {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "Unable to undeclare the queryable");
      ret = RMW_RET_ERROR;
    }
  }

  return ret;
}

///=============================================================================
bool ServiceData::is_shutdown() const
{
  return is_shutdown_.load(std::memory_order_acquire);
}
}  // namespace rmw_zenoh_cpp
