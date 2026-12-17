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

#ifndef DETAIL__RMW_SERVICE_DATA_HPP_
#define DETAIL__RMW_SERVICE_DATA_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

#include <zenoh.hxx>

#include "event.hpp"
#include "liveliness_utils.hpp"
#include "service_type_support.hpp"
#include "type_support_common.hpp"
#include "zenoh_utils.hpp"

#include "rcutils/allocator.h"

#include "rmw/rmw.h"
#include "rmw/ret_types.h"

namespace rmw_zenoh_cpp
{
///=============================================================================
class ServiceData final : public std::enable_shared_from_this<ServiceData>
{
private:
  class PassKey
  {
    friend class ServiceData;
    PassKey() = default;
  };

public:
  // Make a shared_ptr of ServiceData (single allocation with PassKey).
  static std::shared_ptr<ServiceData> make(
    std::shared_ptr<zenoh::Session> session,
    const rmw_node_t * const node,
    const rmw_service_t * rmw_service,
    liveliness::NodeInfo node_info,
    std::size_t node_id,
    std::size_t service_id,
    const std::string & service_name,
    const rosidl_service_type_support_t * type_support,
    const rmw_qos_profile_t * qos_profile);

  ServiceData(
    PassKey,
    const rmw_node_t * rmw_node,
    const rmw_service_t * rmw_service,
    std::shared_ptr<liveliness::Entity> entity,
    std::shared_ptr<zenoh::Session> session,
    zenoh::KeyExpr keyexpr,
    const void * request_type_support_impl,
    const void * response_type_support_impl,
    std::unique_ptr<RequestTypeSupport> request_type_support,
    std::unique_ptr<ResponseTypeSupport> response_type_support);

  // Borrow the immutable TopicInfo owned by this ServiceData's Entity.
  const liveliness::TopicInfo & topic_info() const;

  // Returns true if liveliness token is still valid.
  bool liveliness_is_valid() const;

  // Add a new ZenohQuery to the queue.
  void add_new_query(ZenohQuery && query);

  // Lock-free readiness hint for rmw_wait() pre-scans and zero-timeout calls.
  bool has_data() const noexcept
  {
    return has_data_.load(std::memory_order_acquire);
  }

  // Take a ROS service request.
  rmw_ret_t take_request(
    rmw_service_info_t * request_header,
    void * ros_request,
    bool * taken);

  // Send a service response.
  rmw_ret_t send_response(
    rmw_request_id_t * request_id,
    void * ros_response);

  void set_on_new_request_callback(
    rmw_event_callback_t callback,
    const void * user_data);

  bool queue_has_data_and_attach_condition_if_not(
    rmw_wait_set_data_t * wait_set_data);

  bool detach_condition_and_queue_is_empty(rmw_wait_set_data_t * wait_set_data);

  // Shutdown this ServiceData.
  rmw_ret_t shutdown();

  // Check if this ServiceData is shutdown.
  bool is_shutdown() const;

  // Destructor.
  ~ServiceData();

private:
  struct RequestKey
  {
    size_t gid_hash;
    int64_t seq;
    bool operator==(const RequestKey & other) const noexcept
    {
      return gid_hash == other.gid_hash && seq == other.seq;
    }
  };

  struct RequestKeyHash
  {
    size_t operator()(const RequestKey & k) const noexcept
    {
      return k.gid_hash ^ (static_cast<size_t>(k.seq) * 0x9e3779b97f4a7c15ULL);
    }
  };

  struct InlineQuerySlot
  {
    size_t gid_hash{0};
    int64_t seq{0};
    std::optional<ZenohQuery> query;
  };

  static constexpr size_t kInlineInFlight = 4;

  bool insert_in_flight(size_t gid_hash, int64_t seq, ZenohQuery && query);
  bool take_in_flight(size_t gid_hash, int64_t seq, std::optional<ZenohQuery> & out);
  std::optional<zenoh::ZShmMut> try_allocate_shm(size_t size);

  // Internal mutex.
  mutable std::mutex mutex_;
  // Lock-free mirror of (!is_shutdown_ && !query_queue_.empty()).
  std::atomic<bool> has_data_{false};
  // The parent node.
  const rmw_node_t * rmw_node_;
  // The rmw service.
  const rmw_service_t * rmw_service_;
  // The Entity generated for the service.
  std::shared_ptr<liveliness::Entity> entity_;
  // A shared session.
  std::shared_ptr<zenoh::Session> sess_;
  // An owned keyexpr.
  zenoh::KeyExpr keyexpr_;
  // An owned queryable.
  std::optional<zenoh::Queryable<void>> qable_;
  // Liveliness token for the service.
  std::optional<zenoh::LivelinessToken> token_;
  // Type support fields.
  const void * request_type_support_impl_;
  const void * response_type_support_impl_;
  std::unique_ptr<RequestTypeSupport> request_type_support_;
  std::unique_ptr<ResponseTypeSupport> response_type_support_;
  // Cached context-owned resources.
  std::shared_ptr<ShmContext> shm_;
  bool shm_rpc_enabled_{false};
  bool is_express_{false};
  std::shared_ptr<BufferPool> buffer_pool_;
  // Value-stored queue for incoming queries.
  BoundedQueue<ZenohQuery> query_queue_;
  // In-flight requests (4 inline slots, spilling to a flat single-level map).
  std::array<InlineQuerySlot, kInlineInFlight> inline_queries_;
  std::unordered_map<RequestKey, ZenohQuery, RequestKeyHash> overflow_queries_;
  // Wait set data.
  WaitSetDataSet wait_set_data_;
  // Data callback manager.
  DataCallbackManager data_callback_mgr_;
  // Shutdown flag.
  std::atomic<bool> is_shutdown_;
};
using ServiceDataPtr = std::shared_ptr<ServiceData>;
using ServiceDataConstPtr = std::shared_ptr<const ServiceData>;
}  // namespace rmw_zenoh_cpp

#endif  // DETAIL__RMW_SERVICE_DATA_HPP_
