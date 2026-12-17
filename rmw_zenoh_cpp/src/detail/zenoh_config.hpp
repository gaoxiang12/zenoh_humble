// Copyright 2023 Open Source Robotics Foundation, Inc.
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

#ifndef DETAIL__ZENOH_CONFIG_HPP_
#define DETAIL__ZENOH_CONFIG_HPP_

#include <optional>
#include <unordered_map>
#include <utility>

#include <zenoh.hxx>
#include <zenoh/api/config.hxx>

#include "rmw/ret_types.h"

#define ZENOH_LOG_ENV_VAR_STR "RUST_LOG"
#define ZENOH_LOG_WARN_LEVEL_STR "warn"
#define ZENOH_LOG_INFO_LEVEL_STR "info"

namespace rmw_zenoh_cpp
{
///=============================================================================
enum class ConfigurableEntity : uint8_t
{
  Invalid = 0,
  Session,
  Router
};

///=============================================================================
/// Get the zenoh configuration for a configurable entity.
/// @details The behavior is as follows:
///   - If the environment variable for the entity is set, the z_owned_config_t
///     is configured as per the configuration file retrieved.
///   - If the environment variable is not set, the z_owned_config_t
///     is configured using the rmw_zenoh default configuration file.
/// @param entity The zenoh entity to be configured.
/// @param config The zenoh configuration to be filled.
/// @returns The zenoh configuration to be filled.
[[nodiscard]]
std::optional<zenoh::Config> get_z_config(const ConfigurableEntity & entity);

///=============================================================================
/// Get the number of times rmw_init should try to connect to a zenoh router
/// based on the environment variable ZENOH_ROUTER_CHECK_ATTEMPTS.
/// @details The behavior is as follows:
///   - If not set or 0, the max value is returned.
///   - If less than 0, std::nullopt is returned.
///   - Else value of environment variable is returned.
/// @return The number of times to try connecting to a zenoh router and
///   std::nullopt if establishing a connection to a router is not required.
std::optional<uint64_t> zenoh_router_check_attempts();

///=============================================================================
/// WARN: This configuration parameter is deprecated, please check
/// transport_optimization\pool_size` Config.json parameter instead.
/// Get the amount of shared memory to be pre-allocated for Zenoh SHM operation
/// based on the environment variable ZENOH_SHM_ALLOC_SIZE.
/// @details The behavior is as follows:
///   - If not set or <= 0, nullopt is returned - the default Config value is used.
///   - Else value of environemnt variable is returned.
/// @return The amount of shared memory to be pre-allocated for Zenoh SHM operation
std::optional<size_t> zenoh_shm_alloc_size();

///=============================================================================
/// WARN: This envvar is deprecated and, if set, now used to override corresponding
/// Zenoh Config parameter `transport_optimization\message_size_threshold`.
/// Message size threshold for implicit SHM optimization based on the environment
/// variable ZENOH_SHM_MESSAGE_SIZE_THRESHOLD.
/// Messages smaller than this threshold will not be forwarded through Zenoh SHM
/// @details The behavior is as follows:
///   - If not set or <= 0, nullopt is returned - the default Config value is used.
///   - Else value of environemnt variable is returned.
/// @return The amount of shared memory to be pre-allocated for Zenoh SHM operation
std::optional<size_t> zenoh_shm_message_size_threshold();

///=============================================================================
/// Return true when RMW_ZENOH_DISABLE_GRAPH_CACHE is set to "1" or "true",
/// allowing fixed-topology nodes to skip subscribing to @ros2_lv/<domain>/**.
bool zenoh_disable_graph_cache();

///=============================================================================
/// Return true when RMW_ZENOH_EXPRESS is set to "1" or "true", setting
/// is_express on publishers, queriers, and replies to bypass batching delay.
bool zenoh_enable_express();

///=============================================================================
/// Return true unless RMW_ZENOH_SHM_RPC is explicitly set to "0" or "false".
/// Controls whether ClientData/ServiceData serialize large payloads directly
/// into SHM when SHM is enabled on the session.
bool zenoh_enable_shm_rpc();

///=============================================================================
/// Return optional SHM pool size in bytes for the lazy 8-byte-aligned loaned
/// message provider, configured via RMW_ZENOH_LOANED_SHM_POOL_SIZE_BYTES.
std::optional<size_t> zenoh_loaned_shm_pool_size();

/// Per-publisher budget for raw sensor_msgs/Image frames. Zero keeps the session pools.
size_t zenoh_image_pool_size();
}  // namespace rmw_zenoh_cpp

#endif  // DETAIL__ZENOH_CONFIG_HPP_
