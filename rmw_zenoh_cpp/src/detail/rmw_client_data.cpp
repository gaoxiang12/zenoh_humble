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

#include "rmw_client_data.hpp"

#include <fastcdr/FastBuffer.h>

#include <array>
#include <atomic>
#include <cinttypes>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <new>
#include <string>
#include <string_view>
#include <utility>

#include <zenoh.hxx>

#include "attachment_helpers.hpp"
#include "cdr.hpp"
#include "liveliness_utils.hpp"
#include "logging_macros.hpp"
#include "qos.hpp"
#include "rmw_context_impl_s.hpp"
#include "zenoh_config.hpp"

#include "rcpputils/scope_exit.hpp"

#include "rmw/error_handling.h"
#include "rmw/impl/cpp/macros.hpp"

namespace rmw_zenoh_cpp
{
struct ClientData::ReplyContext
{
  explicit ReplyContext(std::weak_ptr<ClientData> client_wp)
  : wp(std::move(client_wp))
  {}

  std::weak_ptr<ClientData> wp;
  std::atomic<size_t> refcount{1};

  void release() noexcept
  {
    if (refcount.fetch_sub(1, std::memory_order_acq_rel) == 1) {
      delete this;
    }
  }
};

namespace
{
extern "C" void client_reply_c_call(struct z_loaned_reply_t * reply, void * context)
{
  if (reply == nullptr || context == nullptr) {
    return;
  }
  const zenoh::Reply & cpp_reply = zenoh::interop::as_owned_cpp_ref<zenoh::Reply>(reply);
  ClientData::on_reply_trampoline(cpp_reply, context);
}

extern "C" void client_reply_c_drop(void * context)
{
  if (context != nullptr) {
    static_cast<ClientData::ReplyContext *>(context)->release();
  }
}
}  // namespace

///=============================================================================
void ClientData::on_reply_trampoline(const zenoh::Reply & reply, void * context)
{
  auto * ctx = static_cast<ReplyContext *>(context);
  if (!reply.is_ok()) {
    auto reply_err_str = reply.get_err().get_payload().as_string();
    auto locked_client_data = ctx->wp.lock();
    if (locked_client_data != nullptr && locked_client_data->entity_ != nullptr) {
      const auto & topic_info = locked_client_data->entity_->topic_info();
      if (topic_info.has_value()) {
        RMW_ZENOH_LOG_ERROR_NAMED(
          "rmw_zenoh_cpp",
          "z_reply_is_ok returned False Reason: %s for service '%s'",
          reply_err_str.c_str(), topic_info->name_.c_str());
      } else {
        RMW_ZENOH_LOG_ERROR_NAMED(
          "rmw_zenoh_cpp",
          "z_reply_is_ok returned False Reason: %s",
          reply_err_str.c_str());
      }
    } else {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "z_reply_is_ok returned False Reason: %s",
        reply_err_str.c_str());
    }
    return;
  }

  auto client_data = ctx->wp.lock();
  if (client_data == nullptr) {
    const std::string_view ke = reply.get_ok().get_keyexpr().as_string_view();
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Unable to obtain ClientData from data for %.*s.",
      static_cast<int>(ke.size()), ke.data());
    return;
  }

  if (client_data->is_shutdown()) {
    return;
  }

  client_data->add_new_reply(ZenohReply(reply, get_system_time_in_ns()));
}

///=============================================================================
std::shared_ptr<ClientData> ClientData::make(
  std::shared_ptr<zenoh::Session> session,
  const rmw_node_t * const node,
  const rmw_client_t * client,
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

  std::string service_type = request_type_support->get_name();
  size_t suffix_substring_position = service_type.rfind("Request_");
  if (std::string::npos != suffix_substring_position) {
    service_type = service_type.substr(0, suffix_substring_position);
  } else {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Unexpected type %s for client %s. Report this bug",
      service_type.c_str(), service_name.c_str());
    return nullptr;
  }

  const char * type_hash_c_str = "TypeHashNotSupported";

  std::size_t domain_id = node_info.domain_id_;
  auto entity = liveliness::Entity::make(
    session->get_zid(),
    std::to_string(node_id),
    std::to_string(service_id),
    liveliness::EntityType::Client,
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
      "Unable to generate keyexpr for liveliness token for the client %s.",
      service_name.c_str());
    return nullptr;
  }

  zenoh::KeyExpr querier_ke(entity->topic_info()->topic_keyexpr_);
  auto options = zenoh::Session::QuerierOptions::create_default();
  options.target = Z_QUERY_TARGET_ALL_COMPLETE;
  options.is_express = zenoh_enable_express();
  if (querier_ke.intersects(zenoh::KeyExpr("**/_action/get_result/**"))) {
    options.timeout_ms = std::numeric_limits<uint64_t>::max();
  }
  options.consolidation = zenoh::ConsolidationMode::Z_CONSOLIDATION_MODE_NONE;

  zenoh::ZResult result = Z_OK;
  auto querier = session->declare_querier(querier_ke, std::move(options), &result);
  if (result != Z_OK) {
    RMW_SET_ERROR_MSG("unable to create zenoh querier");
    return nullptr;
  }

  auto token = session->liveliness_declare_token(
    zenoh::KeyExpr(entity->liveliness_keyexpr()),
    zenoh::Session::LivelinessDeclarationOptions::create_default(),
    &result);
  if (result != Z_OK) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Unable to create liveliness token for the client.");
    return nullptr;
  }

  auto client_data = std::make_shared<ClientData>(
    PassKey{},
    node,
    client,
    std::move(entity),
    std::move(session),
    std::move(querier),
    std::move(token),
    request_members,
    response_members,
    std::move(request_type_support),
    std::move(response_type_support));

  if (!client_data->init_reply_context()) {
    return nullptr;
  }
  return client_data;
}

///=============================================================================
ClientData::ClientData(
  PassKey,
  const rmw_node_t * rmw_node,
  const rmw_client_t * rmw_client,
  std::shared_ptr<liveliness::Entity> entity,
  std::shared_ptr<zenoh::Session> sess,
  zenoh::Querier querier,
  zenoh::LivelinessToken token,
  const void * request_type_support_impl,
  const void * response_type_support_impl,
  std::unique_ptr<RequestTypeSupport> request_type_support,
  std::unique_ptr<ResponseTypeSupport> response_type_support)
: rmw_node_(rmw_node),
  rmw_client_(rmw_client),
  entity_(std::move(entity)),
  attachment_template_(AttachmentData::make_template(entity_->copy_gid())),
  sess_(std::move(sess)),
  querier_(std::move(querier)),
  token_(std::move(token)),
  request_type_support_impl_(request_type_support_impl),
  response_type_support_impl_(response_type_support_impl),
  request_type_support_(std::move(request_type_support)),
  response_type_support_(std::move(response_type_support)),
  reply_queue_(
    entity_->topic_info()->qos_.history == RMW_QOS_POLICY_HISTORY_KEEP_ALL,
    entity_->topic_info()->qos_.depth),
  sequence_number_(1),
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
bool ClientData::init_reply_context()
{
  reply_ctx_ = new (std::nothrow) ReplyContext(shared_from_this());
  if (reply_ctx_ == nullptr) {
    RMW_SET_ERROR_MSG("failed to allocate client reply context");
    return false;
  }
  return true;
}

///=============================================================================
bool ClientData::try_enter_io() noexcept
{
  const size_t prev = in_flight_.fetch_add(1, std::memory_order_acquire);
  if ((prev & kShutdownBit) != 0) {
    leave_io();
    return false;
  }
  return true;
}

///=============================================================================
void ClientData::leave_io() noexcept
{
  const size_t prev = in_flight_.fetch_sub(1, std::memory_order_release);
  if (prev == (kShutdownBit | 1)) {
    std::lock_guard<std::mutex> lock(shutdown_mutex_);
    shutdown_cv_.notify_all();
  }
}

///=============================================================================
std::optional<zenoh::ZShmMut> ClientData::try_allocate_shm(size_t size)
{
  if (!shm_rpc_enabled_ || shm_ == nullptr || size == 0 || size < shm_->msgsize_threshold) {
    return std::nullopt;
  }
  if (shm_->has_cached_provider()) {
    return shm_->allocate_cached(size);
  }
  if (!try_enter_io()) {
    return std::nullopt;
  }
  auto guard = rcpputils::make_scope_exit([this]() {leave_io();});
  if (sess_ == nullptr) {
    return std::nullopt;
  }
  return shm_->allocate(*sess_, size);
}

///=============================================================================
const liveliness::TopicInfo & ClientData::topic_info() const
{
  return entity_->topic_info().value();
}

///=============================================================================
bool ClientData::liveliness_is_valid() const
{
  return !is_shutdown_.load(std::memory_order_acquire);
}

///=============================================================================
std::array<uint8_t, 16> ClientData::copy_gid() const
{
  return entity_->copy_gid();
}

///=============================================================================
void ClientData::add_new_reply(ZenohReply && reply)
{
  std::optional<ZenohReply> evicted;
  std::unique_lock<std::mutex> lock(mutex_);
  if (is_shutdown_.load(std::memory_order_acquire)) {
    return;
  }
  const rmw_qos_profile_t & adapted_qos_profile = entity_->topic_info().value().qos_;
  if (reply_queue_.push_back(std::move(reply), evicted)) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Query queue depth of %zu reached, discarding oldest Query "
      "for client for %s",
      adapted_qos_profile.depth,
      this->entity_->topic_info().value().topic_keyexpr_.c_str());
  }
  has_data_.store(true, std::memory_order_release);

  wait_set_data_.notify_all();
  lock.unlock();
  data_callback_mgr_.trigger_callback();
}

///=============================================================================
rmw_ret_t ClientData::take_response(
  rmw_service_info_t * request_header,
  void * ros_response,
  bool * taken)
{
  *taken = false;
  if (!has_data_.load(std::memory_order_acquire)) {
    return RMW_RET_OK;
  }

  std::optional<ZenohReply> latest_reply;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (this->is_shutdown() || reply_queue_.empty()) {
      return RMW_RET_OK;
    }
    reply_queue_.pop_front(latest_reply);
    if (reply_queue_.empty()) {
      has_data_.store(false, std::memory_order_release);
    }
  }

  const auto & reply = latest_reply->get_sample();
  if (!reply.is_ok()) {
    RMW_SET_ERROR_MSG("invalid reply sample");
    return RMW_RET_ERROR;
  }

  const zenoh::Sample & sample = reply.get_ok();
  auto raw_attachment = sample.get_attachment();
  if (!raw_attachment.has_value()) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp",
      "ClientData take_response attachment is empty");
    return RMW_RET_ERROR;
  }

  AttachmentData attachment;
  if (!AttachmentData::try_parse(raw_attachment.value().get(), attachment)) {
    RMW_SET_ERROR_MSG("Invalid attachment in client response");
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

  const auto [payload_ptr, payload_size] = borrowed_payload_view(
    sample.get_payload(), thread_local_deser_scratch());
  if (payload_ptr == nullptr || payload_size == 0) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp",
      "ClientData not able to get slice data");
    return RMW_RET_ERROR;
  }

  eprosima::fastcdr::FastBuffer fastbuffer(
    reinterpret_cast<char *>(const_cast<uint8_t *>(payload_ptr)), payload_size);
  rmw_zenoh_cpp::Cdr deser(fastbuffer);
  if (!response_type_support_->deserialize_ros_message(
      deser.get_cdr(),
      ros_response,
      response_type_support_impl_))
  {
    RMW_SET_ERROR_MSG("could not deserialize ROS response");
    return RMW_RET_ERROR;
  }

  request_header->request_id.sequence_number = attachment.sequence_number();
  request_header->source_timestamp = attachment.source_timestamp();
  std::memcpy(request_header->request_id.writer_guid, attachment.gid().data(), 16);
  request_header->received_timestamp = latest_reply->get_received_timestamp();

  *taken = true;
  return RMW_RET_OK;
}

///=============================================================================
rmw_ret_t ClientData::send_request(
  const void * ros_request,
  int64_t * sequence_id)
{
  if (this->is_shutdown()) {
    return RMW_RET_OK;
  }

  rcutils_allocator_t * allocator = &rmw_node_->context->options.allocator;
  if (rmw_node_->context->impl == nullptr) {
    return RMW_RET_INVALID_ARGUMENT;
  }

  const size_t exact_data_length = request_type_support_->get_estimated_serialized_size(
    ros_request, request_type_support_impl_);

  std::optional<zenoh::ZShmMut> shm_buf = try_allocate_shm(exact_data_length);
  zenoh::Bytes payload;

  if (!shm_buf.has_value() && exact_data_length <= kSmallMessageStackThreshold) {
    alignas(8) uint8_t stack_buf[kSmallMessageStackThreshold];
    eprosima::fastcdr::FastBuffer fastbuffer(
      reinterpret_cast<char *>(stack_buf), exact_data_length);
    Cdr ser(fastbuffer);
    if (!request_type_support_->serialize_ros_message(
        ros_request, ser.get_cdr(), request_type_support_impl_))
    {
      return RMW_RET_ERROR;
    }
    payload = make_zbytes_copy(stack_buf, ser.get_serialized_data_length());
  } else {
    uint8_t * request_bytes = nullptr;
    size_t buf_length = exact_data_length;
    std::optional<BufferPool::Buffer> pool_buf;
    if (shm_buf.has_value()) {
      request_bytes = reinterpret_cast<uint8_t *>(shm_buf->data());
      buf_length = shm_buf->len();
    } else {
      if (buffer_pool_ != nullptr) {
        pool_buf = buffer_pool_->allocate(exact_data_length);
      }
      if (pool_buf.has_value() && pool_buf->data != nullptr) {
        request_bytes = pool_buf->data;
      } else {
        request_bytes = static_cast<uint8_t *>(allocator->allocate(
            exact_data_length, allocator->state));
        if (request_bytes == nullptr) {
          RMW_SET_ERROR_MSG("failed allocate request message bytes");
          return RMW_RET_ERROR;
        }
      }
    }
    auto always_free_request_bytes = rcpputils::make_scope_exit(
      [request_bytes, allocator, &shm_buf, &pool_buf, & buffer_pool = buffer_pool_]() {
        if (shm_buf.has_value()) {
          return;
        }
        if (pool_buf.has_value() && pool_buf->data != nullptr && buffer_pool != nullptr) {
          buffer_pool->deallocate(*pool_buf);
          return;
        }
        allocator->deallocate(request_bytes, allocator->state);
      });

    eprosima::fastcdr::FastBuffer fastbuffer(
      reinterpret_cast<char *>(request_bytes), buf_length);
    Cdr ser(fastbuffer);
    if (!request_type_support_->serialize_ros_message(
        ros_request, ser.get_cdr(), request_type_support_impl_))
    {
      return RMW_RET_ERROR;
    }
    const size_t data_length = ser.get_serialized_data_length();
    if (shm_buf.has_value()) {
      if (data_length < shm_buf->len()) {
        std::memset(request_bytes + data_length, 0, shm_buf->len() - data_length);
      }
      payload = zenoh::Bytes(std::move(*shm_buf));
    } else if (pool_buf.has_value() && pool_buf->data != nullptr) {
      payload = buffer_pool_->make_zbytes(*pool_buf, data_length);
    } else {
      payload = make_zbytes_from_allocator(request_bytes, data_length, allocator);
    }
    always_free_request_bytes.cancel();
  }

  if (!try_enter_io()) {
    return RMW_RET_OK;
  }

  *sequence_id = static_cast<int64_t>(sequence_number_.fetch_add(1, std::memory_order_relaxed));
  const int64_t source_timestamp = rmw_zenoh_cpp::get_system_time_in_ns();
  zenoh::Bytes attachment = AttachmentData::serialize_from_template(
    attachment_template_, *sequence_id, source_timestamp);

  reply_ctx_->refcount.fetch_add(1, std::memory_order_relaxed);
  ::z_owned_closure_reply_t c_closure;
  ::z_closure_reply(&c_closure, &client_reply_c_call, &client_reply_c_drop, reply_ctx_);

  ::z_querier_get_options_t c_opts;
  ::z_querier_get_options_default(&c_opts);
  c_opts.payload = zenoh::interop::as_moved_c_ptr(payload);
  c_opts.attachment = zenoh::interop::as_moved_c_ptr(attachment);

  const zenoh::ZResult result = ::z_querier_get(
    zenoh::interop::as_loaned_c_ptr(querier_), "", ::z_move(c_closure), &c_opts);
  leave_io();

  if (result != Z_OK) {
    RMW_ZENOH_LOG_DEBUG_NAMED(
      "rmw_zenoh_cpp",
      "ClientData unable to call get");
    return RMW_RET_ERROR;
  }
  return RMW_RET_OK;
}

///=============================================================================
ClientData::~ClientData()
{
  const rmw_ret_t ret = this->shutdown();
  if (ret != RMW_RET_OK) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Error destructing client /%s.",
      entity_->topic_info().value().name_.c_str());
  }
  if (reply_ctx_ != nullptr) {
    reply_ctx_->release();
    reply_ctx_ = nullptr;
  }
}

//==============================================================================
void ClientData::set_on_new_response_callback(
  rmw_event_callback_t callback,
  const void * user_data)
{
  data_callback_mgr_.set_callback(user_data, std::move(callback));
}

///=============================================================================
bool ClientData::queue_has_data_and_attach_condition_if_not(
  rmw_wait_set_data_t * wait_set_data)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!is_shutdown_.load(std::memory_order_acquire) && !reply_queue_.empty()) {
    return true;
  }
  wait_set_data_.insert(wait_set_data);
  return false;
}

///=============================================================================
bool ClientData::detach_condition_and_queue_is_empty(rmw_wait_set_data_t * wait_set_data)
{
  std::lock_guard<std::mutex> lock(mutex_);
  wait_set_data_.erase(wait_set_data);
  return is_shutdown_.load(std::memory_order_acquire) || reply_queue_.empty();
}

///=============================================================================
rmw_ret_t ClientData::shutdown()
{
  const size_t prev = in_flight_.fetch_or(kShutdownBit, std::memory_order_acq_rel);
  if ((prev & kShutdownBit) != 0) {
    return RMW_RET_OK;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    is_shutdown_.store(true, std::memory_order_release);
    has_data_.store(false, std::memory_order_release);
  }

  if ((prev & ~kShutdownBit) != 0) {
    std::unique_lock<std::mutex> lock(shutdown_mutex_);
    shutdown_cv_.wait(
      lock, [this]() {
        return (in_flight_.load(std::memory_order_acquire) & ~kShutdownBit) == 0;
      });
  }

  rmw_ret_t ret = RMW_RET_OK;
  if (token_.has_value()) {
    zenoh::ZResult result = Z_OK;
    std::move(token_).value().undeclare(&result);
    token_.reset();
    if (result != Z_OK) {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "Unable to undeclare the liveliness token");
      ret = RMW_RET_ERROR;
    }
  }
  zenoh::ZResult result = Z_OK;
  std::move(querier_).undeclare(&result);
  sess_.reset();
  if (result != Z_OK) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Unable to undeclare the querier");
    return RMW_RET_ERROR;
  }

  return ret;
}

///=============================================================================
bool ClientData::is_shutdown() const
{
  return is_shutdown_.load(std::memory_order_acquire);
}
}  // namespace rmw_zenoh_cpp
