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

#include "rmw_context_impl_s.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <zenoh.hxx>

#include "graph_cache.hpp"
#include "guard_condition.hpp"
#include "identifier.hpp"
#include "logging_macros.hpp"
#include "rmw_node_data.hpp"
#include "zenoh_config.hpp"

#include "rcpputils/scope_exit.hpp"
#include "rmw/error_handling.h"
#include "zenoh_utils.hpp"

// Zenoh config key for SHM initialization mode ("lazy" or "init")
static const char * CONFIG_KEY_SHM_MODE =
  "transport/shared_memory/mode";

// Zenoh config key for SHM transport optimization enabled
// When SHM is enabled, rmw_zenoh will use the same SHM segment
// than created for transport_optimization. Hence, it must be enabled.
static const char * CONFIG_KEY_SHM_TRANSPORT_OPTIM_ENABLED =
  "transport/shared_memory/transport_optimization/enabled";

// Zenoh config key for SHM pool size
static const char * CONFIG_KEY_SHM_POOL_SIZE =
  "transport/shared_memory/transport_optimization/pool_size";

// Zenoh config key for SHM threshold size
static const char * CONFIG_KEY_SHM_THRESHOLD_SIZE =
  "transport/shared_memory/transport_optimization/message_size_threshold";


// Bundle all class members into a data struct which can be passed as a
// weak ptr to various threads for thread-safe access without capturing
// "this" ptr by reference.
class rmw_context_impl_s::Data final : public std::enable_shared_from_this<Data>
{
private:
  class PassKey
  {
    friend class Data;
    PassKey() = default;
  };

public:
  // Make a shared_ptr of Data (single allocation with PassKey).
  static std::shared_ptr<Data> make(
    std::size_t domain_id,
    const std::string & enclave)
  {
    auto data = std::make_shared<Data>(PassKey{}, domain_id, enclave);
    data->init();
    return data;
  }

  Data(
    PassKey,
    std::size_t domain_id,
    const std::string & enclave)
  : Data(domain_id, enclave)
  {}

  // Shutdown the Zenoh session.
  rmw_ret_t shutdown()
  {
    rmw_ret_t ret = RMW_RET_OK;
    bool expected = false;
    if (!is_shutdown_.compare_exchange_strong(
        expected, true, std::memory_order_acq_rel,
        std::memory_order_relaxed))
    {
      return ret;
    }

    zenoh::ZResult result;
    // no synchronization is needed here since undeclare will block
    // until inflight callbacks are finished
    if (graph_subscriber_.has_value()) {
      std::move(graph_subscriber_).value().undeclare(&result);
      if (result != Z_OK) {
        RMW_ZENOH_LOG_ERROR_NAMED(
          "rmw_zenoh_cpp",
          "Unable to undeclare the liveliness token");
        return RMW_RET_ERROR;
      }
    }

    // Explicitly close the session before releasing our shared_ptr reference.
    // This calls wait_callbacks() internally (since zenoh commit e5db0ce), which waits
    // for all in-flight callbacks to finish. We call close() here while node-level entities
    // (subscriptions, publishers, etc.) are still alive — at shutdown time, the spin loop
    // has already exited so there are no active callbacks, and wait_callbacks() returns
    // immediately. The session is then marked as closed, so when the shared_ptr refcount
    // eventually reaches zero (after rcl destroys each handle in the normal teardown order),
    // the session destructor finds is_closed()==true and skips the blocking close() call.
    // Pass a ZResult so that a failed close (for example, a timeout) does not throw a
    // zenoh::ZException out of rmw_shutdown(). Zenoh marks the session closed before the
    // part that can time out, and we drop our reference below, so the shutdown has still
    // happened and we return RMW_RET_OK; otherwise rcl would not invalidate the context.
    std::shared_ptr<zenoh::Session> sess;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      sess = std::move(session_);
    }
    if (sess != nullptr) {
      sess->close(zenoh::Session::SessionCloseOptions::create_default(), &result);
      if (result != Z_OK) {
        RMW_ZENOH_LOG_ERROR_NAMED(
          "rmw_zenoh_cpp",
          "Failed to close the Zenoh session (it may have timed out); dropping it anyway.");
      }
    }

    return RMW_RET_OK;
  }

  std::string enclave() const
  {
    return enclave_;
  }

  const std::shared_ptr<zenoh::Session> session() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return session_;
  }

  const std::shared_ptr<rmw_zenoh_cpp::ShmContext> shm() const
  {
    return shm_;
  }

  rmw_guard_condition_t * graph_guard_condition()
  {
    return graph_guard_condition_.get();
  }

  std::size_t get_next_entity_id()
  {
    return next_entity_id_.fetch_add(1, std::memory_order_relaxed);
  }

  bool is_shutdown() const
  {
    return is_shutdown_.load(std::memory_order_acquire);
  }

  bool session_is_valid() const
  {
    if (is_shutdown_.load(std::memory_order_acquire)) {
      return false;
    }
    auto sess = session();
    return sess != nullptr && !sess->is_closed();
  }

  std::shared_ptr<rmw_zenoh_cpp::GraphCache> graph_cache()
  {
    return graph_cache_;
  }

  std::shared_ptr<rmw_zenoh_cpp::BufferPool> serialization_buffer_pool()
  {
    return serialization_buffer_pool_;
  }

  bool create_node_data(
    const rmw_node_t * const node,
    const std::string & ns,
    const std::string & node_name)
  {
    std::shared_ptr<zenoh::Session> local_sess;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (nodes_.count(node) > 0) {
        return false;
      }
      local_sess = session_;
    }

    if (local_sess == nullptr || local_sess->is_closed()) {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "Unable to create NodeData as Zenoh session is invalid.");
      return false;
    }

    auto node_data = rmw_zenoh_cpp::NodeData::make(
      node,
      this->get_next_entity_id(),
      std::move(local_sess),
      domain_id_,
      ns,
      node_name,
      enclave_);
    if (node_data == nullptr) {
      return false;
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (is_shutdown_.load(std::memory_order_acquire) || session_ == nullptr) {
        return false;
      }
      auto node_insertion = nodes_.insert(std::make_pair(node, std::move(node_data)));
      return node_insertion.second;
    }
  }

  std::shared_ptr<rmw_zenoh_cpp::NodeData> get_node_data(const rmw_node_t * const node)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto node_it = nodes_.find(node);
    if (node_it == nodes_.end()) {
      return nullptr;
    }
    return node_it->second;
  }

  void delete_node_data(const rmw_node_t * const node)
  {
    std::shared_ptr<rmw_zenoh_cpp::NodeData> removed;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = nodes_.find(node);
      if (it == nodes_.end()) {
        return;
      }
      removed = std::move(it->second);
      nodes_.erase(it);
    }
    // Destroy NodeData (and undeclare its liveliness token) outside mutex_.
  }

  bool apply_graph_update(zenoh::SampleKind kind, std::string_view keystr)
  {
    switch (kind) {
      case zenoh::SampleKind::Z_SAMPLE_KIND_PUT:
        graph_cache_->parse_put(keystr);
        return true;
      case zenoh::SampleKind::Z_SAMPLE_KIND_DELETE:
        graph_cache_->parse_del(keystr);
        return true;
      default:
        return false;
    }
  }

  void notify_graph_guard_condition()
  {
    rmw_ret_t rmw_ret = rmw_trigger_guard_condition(graph_guard_condition_.get());
    if (RMW_RET_OK != rmw_ret) {
      RMW_ZENOH_LOG_WARN_NAMED(
        "rmw_zenoh_cpp",
        "[update_graph_cache] Unable to trigger graph guard condition.");
    }
  }

  void update_graph_cache(zenoh::SampleKind kind, std::string_view keystr)
  {
    if (apply_graph_update(kind, keystr)) {
      notify_graph_guard_condition();
    }
  }

  // Destructor.
  ~Data()
  {
    auto ret = this->shutdown();
    nodes_.clear();
    static_cast<void>(ret);
  }

private:
  // Private Constructor, to force the use of the make() method which returns a shared_ptr.
  Data(
    std::size_t domain_id,
    const std::string & enclave)
  : domain_id_(domain_id),
    enclave_(enclave),
    is_shutdown_(false),
    next_entity_id_(0),
    nodes_({}),
    liveliness_keyexpr_(rmw_zenoh_cpp::liveliness::subscription_token(domain_id))
  {
    // Initialize the zenoh configuration.
    std::optional<zenoh::Config> config = rmw_zenoh_cpp::get_z_config(
      rmw_zenoh_cpp::ConfigurableEntity::Session);

    if (!config.has_value()) {
      throw std::runtime_error("Error configuring Zenoh session.");
    }

    // Insert or replace some Config parameters based on environment variables.
    {
      // Handle SHM allocation size.
      if (const auto shm_alloc_size = rmw_zenoh_cpp::zenoh_shm_alloc_size() ) {
        RMW_ZENOH_LOG_INFO_NAMED(
          "rmw_zenoh_cpp",
          "ZENOH_SHM_ALLOC_SIZE=%d overriding the configuration key '%s'.",
          shm_alloc_size.value(), CONFIG_KEY_SHM_POOL_SIZE);
        config.value().insert_json5(
          CONFIG_KEY_SHM_POOL_SIZE,
          std::to_string(shm_alloc_size.value()));
      }

      // Handle SHM message size threshold.
      if (const auto shm_threshold = rmw_zenoh_cpp::zenoh_shm_message_size_threshold() ) {
        RMW_ZENOH_LOG_INFO_NAMED(
          "rmw_zenoh_cpp",
          "ZENOH_SHM_MESSAGE_SIZE_THRESHOLD=%d overriding the configuration key '%s'.",
          shm_threshold.value(), CONFIG_KEY_SHM_THRESHOLD_SIZE);
        config.value().insert_json5(
          CONFIG_KEY_SHM_THRESHOLD_SIZE,
          std::to_string(shm_threshold.value()));
      }
    }

    zenoh::ZResult result;

    // Get shm configuration.
    bool shm_enabled = false;
    bool shm_init_eager = false;
    std::size_t shm_pool_size = 0;
    std::size_t msgsize_threshold = 4096;
    {
      // Check is transport/shared_memory/enabled == true in Zenoh config
      std::string shm_enabled_val = config.value().get(Z_CONFIG_SHARED_MEMORY_KEY, &result);
      if (result == Z_OK) {
        shm_enabled = shm_enabled_val == "true" ? true : false;
      } else {
        RMW_ZENOH_LOG_ERROR_NAMED(
          "rmw_zenoh_cpp",
          "Not able to get %s from the config file",
          Z_CONFIG_SHARED_MEMORY_KEY);
      }

      // Check if transport/shared_memory/transport_optimization/enabled == true in Zenoh config
      // When SHM is enabled, rmw_zenoh will use the same SHM segment than created for
      // transport_optimization. Hence, we force transport_optimization to be enabled.
      if (shm_enabled) {
        std::string shm_mode_val = config.value().get(CONFIG_KEY_SHM_MODE, &result);
        if (result == Z_OK && (shm_mode_val == "\"init\"" || shm_mode_val == "init")) {
          shm_init_eager = true;
        }
        std::string transport_optim_enabled_val =
          config.value().get(CONFIG_KEY_SHM_TRANSPORT_OPTIM_ENABLED, &result);
        if (result == Z_OK) {
          if (transport_optim_enabled_val != "true") {
            RMW_ZENOH_LOG_INFO_NAMED(
              "rmw_zenoh_cpp",
              "SHM is enabled but transport_optimization is not while required "
              "- overwritting '%s: true' in config.",
              CONFIG_KEY_SHM_TRANSPORT_OPTIM_ENABLED);
            config.value().insert_json5(
              CONFIG_KEY_SHM_TRANSPORT_OPTIM_ENABLED,
              "true");
          }
        } else {
          RMW_ZENOH_LOG_ERROR_NAMED(
            "rmw_zenoh_cpp",
            "Not able to get %s from the config file",
            CONFIG_KEY_SHM_TRANSPORT_OPTIM_ENABLED);
        }
      }

      std::string shm_size_threshold_val = config.value().get(
        CONFIG_KEY_SHM_THRESHOLD_SIZE,
        &result);
      if (result == Z_OK) {
        try {
          msgsize_threshold = std::stoull(shm_size_threshold_val);
        } catch (const std::invalid_argument & e) {
          RMW_ZENOH_LOG_ERROR_NAMED(
            "rmw_zenoh_cpp",
            "Not able to get %s from the config file: invalid argument: %s",
            CONFIG_KEY_SHM_THRESHOLD_SIZE,
            e.what()
          );
        } catch (const std::out_of_range & e) {
          RMW_ZENOH_LOG_ERROR_NAMED(
            "rmw_zenoh_cpp",
            "Not able to get %s from the config file: out of range: %s",
            CONFIG_KEY_SHM_THRESHOLD_SIZE,
            e.what()
          );
        }
      } else {
        RMW_ZENOH_LOG_ERROR_NAMED(
          "rmw_zenoh_cpp",
          "Not able to get %s from the config file",
          CONFIG_KEY_SHM_THRESHOLD_SIZE);
      }

      std::string shm_pool_size_val = config.value().get(
        CONFIG_KEY_SHM_POOL_SIZE,
        &result);
      if (result == Z_OK) {
        try {
          shm_pool_size = std::stoull(shm_pool_size_val);
        } catch (const std::invalid_argument & e) {
          RMW_ZENOH_LOG_ERROR_NAMED(
            "rmw_zenoh_cpp",
            "Not able to get %s from the config file: invalid argument: %s",
            CONFIG_KEY_SHM_POOL_SIZE,
            e.what()
          );
        } catch (const std::out_of_range & e) {
          RMW_ZENOH_LOG_ERROR_NAMED(
            "rmw_zenoh_cpp",
            "Not able to get %s from the config file: out of range: %s",
            CONFIG_KEY_SHM_POOL_SIZE,
            e.what()
          );
        }
      } else {
        RMW_ZENOH_LOG_ERROR_NAMED(
          "rmw_zenoh_cpp",
          "Not able to get %s from the config file",
          CONFIG_KEY_SHM_POOL_SIZE);
      }
    }

    // Initialize the zenoh session.
    session_ = std::make_shared<zenoh::Session>(
      std::move(config.value()),
      zenoh::Session::SessionOptions::create_default(),
      &result);
    if (result != Z_OK) {
      throw std::runtime_error("Error setting up zenoh session. ");
    }

    // Verify if the zenoh router is running if configured.
    // Poll with exponential backoff inside each 1-second attempt window so startup
    // proceeds quickly when the router connects early while keeping the same total
    // timeout budget and 1-second warning cadence.
    const std::optional<uint64_t> configured_connection_attempts =
      rmw_zenoh_cpp::zenoh_router_check_attempts();
    if (configured_connection_attempts.has_value()) {
      uint64_t connection_attempts = 0;
      constexpr std::chrono::milliseconds kAttemptWindow(1000);
      constexpr std::chrono::milliseconds kInitialBackoff(10);
      constexpr std::chrono::milliseconds kMaxBackoff(250);
      while (connection_attempts < configured_connection_attempts.value()) {
        zenoh::ZResult check_result;
        const auto zids = this->session_->get_routers_z_id(&check_result);
        if (check_result == Z_OK && !zids.empty()) {
          break;
        }
        RMW_ZENOH_LOG_WARN_NAMED(
          "rmw_zenoh_cpp",
          "Unable to connect to a Zenoh router. "
          "Have you started a router with `ros2 run rmw_zenoh_cpp rmw_zenohd`?");
        if (++connection_attempts >= configured_connection_attempts.value()) {
          RMW_ZENOH_LOG_WARN_NAMED(
            "rmw_zenoh_cpp",
            "Unable to connect to a Zenoh router after %zu attempt(s). "
            "Please ensure that a Zenoh router is running and can be reached. "
            "You may increase the number of attempts to check for a router by "
            "setting the ZENOH_ROUTER_CHECK_ATTEMPTS environment variable. "
            "Proceeding with initialization but other peers will not discover "
            "or receive data from peers in this session until a router is started.",
            configured_connection_attempts.value());
          break;
        }
        const auto window_end = std::chrono::steady_clock::now() + kAttemptWindow;
        auto backoff = kInitialBackoff;
        bool connected = false;
        while (true) {
          const auto now = std::chrono::steady_clock::now();
          if (now >= window_end) {
            break;
          }
          const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            window_end - now);
          const auto step = std::min(backoff, std::max(std::chrono::milliseconds(1), remaining));
          std::this_thread::sleep_for(step);
          const auto retry_zids = this->session_->get_routers_z_id(&check_result);
          if (check_result == Z_OK && !retry_zids.empty()) {
            connected = true;
            break;
          }
          backoff = std::min(backoff * 2, kMaxBackoff);
        }
        if (connected) {
          break;
        }
      }
    }

    // Initialize the graph cache (liveliness discovery is started in init() unless disabled).
    graph_cache_ =
      std::make_shared<rmw_zenoh_cpp::GraphCache>(this->session_->get_zid());

    // Initialize the shm subsystem if shared_memory is enabled in the config
    if (shm_enabled) {
      RMW_ZENOH_LOG_DEBUG_NAMED(
        "rmw_zenoh_cpp",
        "SHM is enabled - allocated size: %zu - msg size threshold: %zu",
        shm_pool_size,
        msgsize_threshold);

      shm_ = std::make_shared<rmw_zenoh_cpp::ShmContext>(
        msgsize_threshold, shm_pool_size, shm_init_eager);
      if (shm_init_eager) {
        shm_->get_shm_provider(*session_, true);
      }
    } else {
      RMW_ZENOH_LOG_DEBUG_NAMED("rmw_zenoh_cpp", "SHM is disabled");
    }

    graph_guard_condition_ = std::make_unique<rmw_guard_condition_t>();
    graph_guard_condition_->implementation_identifier = rmw_zenoh_cpp::rmw_zenoh_identifier;
    graph_guard_condition_->data = &guard_condition_data_;

    // Initialize the serialization buffer pool.
    serialization_buffer_pool_ = std::make_shared<rmw_zenoh_cpp::BufferPool>();
  }

  void init()
  {
    if (rmw_zenoh_cpp::zenoh_disable_graph_cache()) {
      RMW_ZENOH_LOG_INFO_NAMED(
        "rmw_zenoh_cpp",
        "RMW_ZENOH_DISABLE_GRAPH_CACHE is enabled; skipping @ros2_lv graph discovery.");
      return;
    }

    // Subscribe to live liveliness updates (history = false) FIRST while buffering events,
    // then run a single synchronous liveliness_get() snapshot and replay buffered updates
    // in order. This avoids the duplicate full-graph fetch/parse from history = true while
    // keeping the initial graph populated before rmw_init() returns and preserving ordering.
    zenoh::Session::LivelinessSubscriberOptions sub_options =
      zenoh::Session::LivelinessSubscriberOptions::create_default();
    sub_options.history = false;

    std::weak_ptr<Data> context_impl_data_wp = shared_from_this();
    zenoh::ZResult result;
    graph_subscriber_ = session_->liveliness_declare_subscriber(
      liveliness_keyexpr_,
      [context_impl_data_wp](const zenoh::Sample & sample) {
        std::shared_ptr<Data> context_impl_data = context_impl_data_wp.lock();
        if (context_impl_data == nullptr) {
          RMW_ZENOH_LOG_ERROR_NAMED("rmw_zenoh_cpp", "Unable to obtain context_impl.");
          return;
        }
        const std::string_view keystr = sample.get_keyexpr().as_string_view();
        const zenoh::SampleKind kind = sample.get_kind();
        if (!context_impl_data->graph_initialized_.load(std::memory_order_acquire)) {
          std::lock_guard<std::mutex> lock(context_impl_data->graph_init_mutex_);
          if (!context_impl_data->graph_initialized_.load(std::memory_order_relaxed)) {
            context_impl_data->pending_graph_events_.emplace_back(kind, std::string(keystr));
            return;
          }
        }
        context_impl_data->update_graph_cache(kind, keystr);
      },
      zenoh::closures::none,
      std::move(sub_options),
      &result);

    if (result != Z_OK) {
      RMW_SET_ERROR_MSG("unable to create zenoh subscription");
      throw std::runtime_error("Unable to subscribe to ROS graph updates.");
    }

    auto replies = session_->liveliness_get(
      liveliness_keyexpr_,
      zenoh::channels::FifoChannel(SIZE_MAX - 1),
      zenoh::Session::LivelinessGetOptions::create_default(),
      &result);
    if (result != Z_OK) {
      throw std::runtime_error("Error getting liveliness. ");
    }

    for (auto res = replies.recv(); std::holds_alternative<zenoh::Reply>(res);
      res = replies.recv())
    {
      const zenoh::Reply & reply = std::get<zenoh::Reply>(res);
      if (reply.is_ok()) {
        const auto & sample = reply.get_ok();
        graph_cache_->parse_put(sample.get_keyexpr().as_string_view(), true);
      } else {
        RMW_ZENOH_LOG_DEBUG_NAMED(
          "rmw_zenoh_cpp", "[rmw_context_impl_s] z_call received an invalid reply.\n");
      }
    }

    bool replayed_any = false;
    {
      std::lock_guard<std::mutex> lock(graph_init_mutex_);
      for (const auto & [kind, keystr] : pending_graph_events_) {
        if (apply_graph_update(kind, keystr)) {
          replayed_any = true;
        }
      }
      pending_graph_events_.clear();
      pending_graph_events_.shrink_to_fit();
      graph_initialized_.store(true, std::memory_order_release);
    }
    if (replayed_any) {
      notify_graph_guard_condition();
    }
  }

  // Mutex to lock when accessing members.
  mutable std::mutex mutex_;
  // The ROS domain id of this context.
  std::size_t domain_id_;
  // Enclave, name used to find security artifacts in a sros2 keystore.
  std::string enclave_;
  // An owned session.
  std::shared_ptr<zenoh::Session> session_;
  // An optional SHM context that is initialized if SHM is enabled in the
  // zenoh session config.
  std::shared_ptr<rmw_zenoh_cpp::ShmContext> shm_;
  // Graph cache.
  std::shared_ptr<rmw_zenoh_cpp::GraphCache> graph_cache_;
  // Pool of serialization buffers.
  std::shared_ptr<rmw_zenoh_cpp::BufferPool> serialization_buffer_pool_;
  // ROS graph liveliness subscriber.
  // The graph_subscriber *must* exist in order for anything in this Data class,
  // and hence rmw_zenoh_cpp, to work.
  // However, zenoh::Subscriber does not have an empty constructor,
  // so just declaring this as a zenoh::Subscriber fails to compile.
  // We work around that by wrapping it in a std::optional,
  // so the std::optional gets constructed at Data constructor time,
  // and then we initialize graph_subscriber_ later. Note that the zenoh-cpp API
  // liveliness_declare_subscriber() throws an exception if it fails,
  // so this should all be safe to do.
  std::optional<zenoh::Subscriber<void>> graph_subscriber_;
  // Equivalent to rmw_dds_common::Context's guard condition.
  // Guard condition that should be triggered when the graph changes.
  std::unique_ptr<rmw_guard_condition_t> graph_guard_condition_;
  // The GuardCondition data structure.
  rmw_zenoh_cpp::GuardCondition guard_condition_data_;
  // Shutdown flag.
  std::atomic<bool> is_shutdown_;
  // A counter to assign a local id for every entity created in this session.
  std::atomic<std::size_t> next_entity_id_;
  // Nodes created from this context.
  std::unordered_map<const rmw_node_t *, std::shared_ptr<rmw_zenoh_cpp::NodeData>> nodes_;

  std::atomic<bool> graph_initialized_{false};
  std::mutex graph_init_mutex_;
  std::vector<std::pair<zenoh::SampleKind, std::string>> pending_graph_events_;

  zenoh::KeyExpr liveliness_keyexpr_;
};

///=============================================================================
rmw_context_impl_s::rmw_context_impl_s(
  const std::size_t domain_id,
  const std::string & enclave)
{
  data_ = Data::make(domain_id, enclave);
}

///=============================================================================
rmw_context_impl_s::~rmw_context_impl_s()
{
  this->shutdown();
}

///=============================================================================
std::string rmw_context_impl_s::enclave() const
{
  return data_->enclave();
}

///=============================================================================
const std::shared_ptr<zenoh::Session> rmw_context_impl_s::session() const
{
  return data_->session();
}

///=============================================================================
const std::shared_ptr<rmw_zenoh_cpp::ShmContext> rmw_context_impl_s::shm() const
{
  return data_->shm();
}

///=============================================================================
rmw_guard_condition_t * rmw_context_impl_s::graph_guard_condition()
{
  return data_->graph_guard_condition();
}

///=============================================================================
std::size_t rmw_context_impl_s::get_next_entity_id()
{
  return data_->get_next_entity_id();
}

///=============================================================================
rmw_ret_t rmw_context_impl_s::shutdown()
{
  return data_->shutdown();
}

///=============================================================================
bool rmw_context_impl_s::is_shutdown() const
{
  return data_->is_shutdown();
}

///=============================================================================
bool rmw_context_impl_s::session_is_valid() const
{
  return data_->session_is_valid();
}

///=============================================================================
std::shared_ptr<rmw_zenoh_cpp::GraphCache> rmw_context_impl_s::graph_cache()
{
  return data_->graph_cache();
}

///=============================================================================
std::shared_ptr<rmw_zenoh_cpp::BufferPool> rmw_context_impl_s::serialization_buffer_pool()
{
  return data_->serialization_buffer_pool();
}

///=============================================================================
bool rmw_context_impl_s::create_node_data(
  const rmw_node_t * const node,
  const std::string & ns,
  const std::string & node_name)
{
  return data_->create_node_data(node, ns, node_name);
}

///=============================================================================
std::shared_ptr<rmw_zenoh_cpp::NodeData> rmw_context_impl_s::get_node_data(
  const rmw_node_t * const node)
{
  return data_->get_node_data(node);
}

///=============================================================================
void rmw_context_impl_s::delete_node_data(const rmw_node_t * const node)
{
  data_->delete_node_data(node);
}
