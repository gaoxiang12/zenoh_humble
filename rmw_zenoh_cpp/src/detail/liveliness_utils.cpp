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

#include "liveliness_utils.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstring>
#include <functional>
#include <limits>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include <zenoh.hxx>

#include "logging_macros.hpp"
#include "qos.hpp"
#include "simplified_xxhash3.hpp"

#include "rcpputils/scope_exit.hpp"

#include "rmw/error_handling.h"
#include "rmw/qos_profiles.h"

namespace rmw_zenoh_cpp
{
namespace liveliness
{
///=============================================================================
NodeInfo::NodeInfo(
  std::size_t domain_id,
  std::string ns,
  std::string name,
  std::string enclave)
: domain_id_(std::move(domain_id)),
  ns_(std::move(ns)),
  name_(std::move(name)),
  enclave_(std::move(enclave))
{
  // Do nothing.
}

namespace
{
// Helper function to create a copy of a string after removing any
// leading or trailing slashes.
std::string strip_slashes(const std::string & str)
{
  std::string ret = str;
  std::size_t start = 0;
  std::size_t end = str.length() - 1;
  if (str[0] == '/') {
    ++start;
  }
  if (str[end] == '/') {
    --end;
  }
  return ret.substr(start, end - start + 1);
}
}  // namespace
///=============================================================================
TopicInfo::TopicInfo(
  std::size_t domain_id,
  std::string name,
  std::string type,
  std::string type_hash,
  rmw_qos_profile_t qos)
: name_(std::move(name)),
  type_(std::move(type)),
  type_hash_(std::move(type_hash)),
  qos_(std::move(qos))
{
  topic_keyexpr_ = std::to_string(domain_id);
  topic_keyexpr_ += "/";
  topic_keyexpr_ += strip_slashes(name_);
  topic_keyexpr_ += "/";
  topic_keyexpr_ += type_;
  topic_keyexpr_ += "/";
  topic_keyexpr_ += type_hash_;
}

///=============================================================================
namespace
{
/// Enum of liveliness key-expression components.
enum KeyexprIndex
{
  AdminSpace,
  DomainId,
  Zid,
  Nid,
  Id,
  EntityStr,
  Enclave,
  Namespace,
  NodeName,
  TopicName,
  TopicType,
  TopicTypeHash,
  TopicQoS
};

// Every keyexpression will have components upto node name.
#define KEYEXPR_INDEX_MIN KeyexprIndex::NodeName
#define KEYEXPR_INDEX_MAX KeyexprIndex::TopicQoS

/// The admin space used to prefix the liveliness tokens.
static const char ADMIN_SPACE[] = "@ros2_lv";
static const char NODE_STR[] = "NN";
static const char PUB_STR[] = "MP";
static const char SUB_STR[] = "MS";
static const char SRV_STR[] = "SS";
static const char CLI_STR[] = "SC";
static const char KEYEXPR_DELIMITER = '/';
static const char SLASH_REPLACEMENT = '%';
static const char QOS_DELIMITER = ':';
static const char QOS_COMPONENT_DELIMITER = ',';

static const std::unordered_map<EntityType, std::string> entity_to_str = {
  {EntityType::Node, NODE_STR},
  {EntityType::Publisher, PUB_STR},
  {EntityType::Subscription, SUB_STR},
  {EntityType::Service, SRV_STR},
  {EntityType::Client, CLI_STR}
};

std::optional<EntityType> parse_entity_type(std::string_view s) noexcept
{
  if (s == NODE_STR) {
    return EntityType::Node;
  }
  if (s == PUB_STR) {
    return EntityType::Publisher;
  }
  if (s == SUB_STR) {
    return EntityType::Subscription;
  }
  if (s == SRV_STR) {
    return EntityType::Service;
  }
  if (s == CLI_STR) {
    return EntityType::Client;
  }
  return std::nullopt;
}

std::string demangle_sv(std::string_view input)
{
  std::string output(input);
  std::replace(output.begin(), output.end(), SLASH_REPLACEMENT, '/');
  return output;
}

template<size_t N>
size_t split_keyexpr(
  std::string_view keyexpr,
  std::array<std::string_view, N> & out,
  const char delim = KEYEXPR_DELIMITER,
  bool * has_empty = nullptr) noexcept
{
  size_t count = 0;
  size_t start = 0;
  if (has_empty != nullptr) {
    *has_empty = false;
  }
  while (true) {
    const size_t end = keyexpr.find(delim, start);
    const std::string_view part = (end == std::string_view::npos) ?
      keyexpr.substr(start) : keyexpr.substr(start, end - start);
    if (has_empty != nullptr && part.empty()) {
      *has_empty = true;
    }
    if (count < N) {
      out[count] = part;
    }
    ++count;
    if (end == std::string_view::npos) {
      break;
    }
    start = end + 1;
  }
  return count;
}

///=============================================================================
// Helper function to convert string_view to an unsigned/integer type without allocations.
template<typename T>
std::optional<T> str_to_size_t(std::string_view str, const T default_value)
{
  if (str.empty()) {
    return default_value;
  }
  uint64_t num = 0;
  const char * begin = str.data();
  const char * end = str.data() + str.size();
  const auto res = std::from_chars(begin, end, num, 10);
  if (res.ec == std::errc::result_out_of_range ||
    num > static_cast<uint64_t>(std::numeric_limits<T>::max()))
  {
    RMW_SET_ERROR_MSG(
      "an undefined error occurred while getting the number, this may be an overflow");
    return std::nullopt;
  }
  if (res.ptr == begin) {
    RMW_SET_ERROR_MSG("no valid numbers available");
    return std::nullopt;
  }
  if (res.ptr != end) {
    RMW_SET_ERROR_MSG("non-numeric values");
    return std::nullopt;
  }
  return static_cast<T>(num);
}

std::optional<rmw_qos_history_policy_e> parse_qos_history(
  std::string_view s, rmw_qos_history_policy_e def)
{
  if (s.empty()) {
    return def;
  }
  auto val = str_to_size_t<uint32_t>(s, 0);
  if (!val.has_value()) {
    return std::nullopt;
  }
  switch (*val) {
    case RMW_QOS_POLICY_HISTORY_SYSTEM_DEFAULT:
    case RMW_QOS_POLICY_HISTORY_KEEP_LAST:
    case RMW_QOS_POLICY_HISTORY_KEEP_ALL:
    case RMW_QOS_POLICY_HISTORY_UNKNOWN:
      return static_cast<rmw_qos_history_policy_e>(*val);
    default:
      return std::nullopt;
  }
}

std::optional<rmw_qos_reliability_policy_e> parse_qos_reliability(
  std::string_view s, rmw_qos_reliability_policy_e def)
{
  if (s.empty()) {
    return def;
  }
  auto val = str_to_size_t<uint32_t>(s, 0);
  if (!val.has_value()) {
    return std::nullopt;
  }
  switch (*val) {
    case RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT:
    case RMW_QOS_POLICY_RELIABILITY_RELIABLE:
    case RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT:
    case RMW_QOS_POLICY_RELIABILITY_UNKNOWN:
      return static_cast<rmw_qos_reliability_policy_e>(*val);
    default:
      return std::nullopt;
  }
}

std::optional<rmw_qos_durability_policy_e> parse_qos_durability(
  std::string_view s, rmw_qos_durability_policy_e def)
{
  if (s.empty()) {
    return def;
  }
  auto val = str_to_size_t<uint32_t>(s, 0);
  if (!val.has_value()) {
    return std::nullopt;
  }
  switch (*val) {
    case RMW_QOS_POLICY_DURABILITY_SYSTEM_DEFAULT:
    case RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL:
    case RMW_QOS_POLICY_DURABILITY_VOLATILE:
    case RMW_QOS_POLICY_DURABILITY_UNKNOWN:
      return static_cast<rmw_qos_durability_policy_e>(*val);
    default:
      return std::nullopt;
  }
}

std::optional<rmw_qos_liveliness_policy_e> parse_qos_liveliness(
  std::string_view s, rmw_qos_liveliness_policy_e def)
{
  if (s.empty()) {
    return def;
  }
  auto val = str_to_size_t<uint32_t>(s, 0);
  if (!val.has_value()) {
    return std::nullopt;
  }
  switch (*val) {
    case RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT:
    case RMW_QOS_POLICY_LIVELINESS_AUTOMATIC:
    case RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC:
    case RMW_QOS_POLICY_LIVELINESS_UNKNOWN:
      return static_cast<rmw_qos_liveliness_policy_e>(*val);
    default:
      return std::nullopt;
  }
}
}  // namespace

///=============================================================================
// TODO(Yadunund): Rely on maps to retrieve strings.
std::string qos_to_keyexpr(const rmw_qos_profile_t & qos)
{
  std::string keyexpr = "";
  const rmw_qos_profile_t & default_qos = QoS::get().default_qos();

  // Reliability.
  if (qos.reliability != default_qos.reliability) {
    keyexpr += std::to_string(qos.reliability);
  }
  keyexpr += QOS_DELIMITER;

  // Durability.
  if (qos.durability != default_qos.durability) {
    keyexpr += std::to_string(qos.durability);
  }
  keyexpr += QOS_DELIMITER;

  // History.
  if (qos.history != default_qos.history) {
    keyexpr += std::to_string(qos.history);
  }
  keyexpr += QOS_COMPONENT_DELIMITER;
  if (qos.depth != default_qos.depth) {
    keyexpr += std::to_string(qos.depth);
  }
  keyexpr += QOS_DELIMITER;

  // Deadline.
  if (qos.deadline.sec != default_qos.deadline.sec) {
    keyexpr += std::to_string(qos.deadline.sec);
  }
  keyexpr += QOS_COMPONENT_DELIMITER;
  if (qos.deadline.nsec != default_qos.deadline.nsec) {
    keyexpr += std::to_string(qos.deadline.nsec);
  }
  keyexpr += QOS_DELIMITER;

  // Lifespan.
  if (qos.lifespan.sec != default_qos.lifespan.sec) {
    keyexpr += std::to_string(qos.lifespan.sec);
  }
  keyexpr += QOS_COMPONENT_DELIMITER;
  if (qos.lifespan.nsec != default_qos.lifespan.nsec) {
    keyexpr += std::to_string(qos.lifespan.nsec);
  }
  keyexpr += QOS_DELIMITER;

  // Liveliness.
  if (qos.liveliness != default_qos.liveliness) {
    keyexpr += std::to_string(qos.liveliness);
  }
  keyexpr += QOS_COMPONENT_DELIMITER;
  if (qos.liveliness_lease_duration.sec != default_qos.liveliness_lease_duration.sec) {
    keyexpr += std::to_string(qos.liveliness_lease_duration.sec);
  }
  keyexpr += QOS_COMPONENT_DELIMITER;
  if (qos.liveliness_lease_duration.nsec != default_qos.liveliness_lease_duration.nsec) {
    keyexpr += std::to_string(qos.liveliness_lease_duration.nsec);
  }

  return keyexpr;
}

///=============================================================================
std::optional<rmw_qos_profile_t> keyexpr_to_qos(std::string_view keyexpr)
{
  const rmw_qos_profile_t & default_qos = QoS::get().default_qos();
  rmw_qos_profile_t qos = rmw_qos_profile_unknown;

  std::array<std::string_view, 6> parts;
  if (split_keyexpr(keyexpr, parts, QOS_DELIMITER) < 6) {
    return std::nullopt;
  }
  std::array<std::string_view, 2> history_parts;
  if (split_keyexpr(parts[2], history_parts, QOS_COMPONENT_DELIMITER) < 2) {
    return std::nullopt;
  }
  std::array<std::string_view, 2> deadline_parts;
  if (split_keyexpr(parts[3], deadline_parts, QOS_COMPONENT_DELIMITER) < 2) {
    return std::nullopt;
  }
  std::array<std::string_view, 2> lifespan_parts;
  if (split_keyexpr(parts[4], lifespan_parts, QOS_COMPONENT_DELIMITER) < 2) {
    return std::nullopt;
  }
  std::array<std::string_view, 3> liveliness_parts;
  if (split_keyexpr(parts[5], liveliness_parts, QOS_COMPONENT_DELIMITER) < 3) {
    return std::nullopt;
  }

  const auto maybe_history = parse_qos_history(history_parts[0], default_qos.history);
  const auto maybe_reliability = parse_qos_reliability(parts[0], default_qos.reliability);
  const auto maybe_durability = parse_qos_durability(parts[1], default_qos.durability);
  const auto maybe_liveliness = parse_qos_liveliness(liveliness_parts[0], default_qos.liveliness);
  if (!maybe_history.has_value() || !maybe_reliability.has_value() ||
    !maybe_durability.has_value() || !maybe_liveliness.has_value())
  {
    RMW_SET_ERROR_MSG("Error setting QoS values from strings");
    return std::nullopt;
  }
  qos.history = *maybe_history;
  qos.reliability = *maybe_reliability;
  qos.durability = *maybe_durability;
  qos.liveliness = *maybe_liveliness;
  const auto maybe_depth = str_to_size_t(history_parts[1], default_qos.depth);
  const auto maybe_deadline_s = str_to_size_t(deadline_parts[0], default_qos.deadline.sec);
  const auto maybe_deadline_ns = str_to_size_t(deadline_parts[1], default_qos.deadline.nsec);
  const auto maybe_lifespan_s = str_to_size_t(lifespan_parts[0], default_qos.lifespan.sec);
  const auto maybe_lifespan_ns = str_to_size_t(lifespan_parts[1], default_qos.lifespan.nsec);
  const auto maybe_liveliness_s = str_to_size_t(
    liveliness_parts[1],
    default_qos.liveliness_lease_duration.sec);
  const auto maybe_liveliness_ns = str_to_size_t(
    liveliness_parts[2],
    default_qos.liveliness_lease_duration.nsec);
  if (maybe_depth == std::nullopt ||
    maybe_deadline_s == std::nullopt ||
    maybe_deadline_ns == std::nullopt ||
    maybe_lifespan_s == std::nullopt ||
    maybe_lifespan_ns == std::nullopt ||
    maybe_liveliness_s == std::nullopt ||
    maybe_liveliness_ns == std::nullopt)
  {
    // Error already set.
    return std::nullopt;
  }
  qos.depth = *maybe_depth;
  qos.deadline.sec = *maybe_deadline_s;
  qos.deadline.nsec = *maybe_deadline_ns;
  qos.lifespan.sec = *maybe_lifespan_s;
  qos.lifespan.nsec = *maybe_lifespan_ns;
  qos.liveliness_lease_duration.sec = *maybe_liveliness_s;
  qos.liveliness_lease_duration.nsec = *maybe_liveliness_ns;

  return qos;
}

///=============================================================================
std::string subscription_token(size_t domain_id)
{
  std::string token = std::string(ADMIN_SPACE) + "/" + std::to_string(domain_id) + "/**";
  return token;
}

///=============================================================================
Entity::Entity(
  std::string zid,
  std::string nid,
  std::string id,
  EntityType type,
  NodeInfo node_info,
  std::optional<TopicInfo> topic_info)
: zid_(std::move(zid)),
  nid_(std::move(nid)),
  id_(std::move(id)),
  type_(std::move(type)),
  node_info_(std::move(node_info)),
  topic_info_(std::move(topic_info))
{
  std::string keyexpr_parts[KEYEXPR_INDEX_MAX + 1] {};
  keyexpr_parts[KeyexprIndex::AdminSpace] = ADMIN_SPACE;
  keyexpr_parts[KeyexprIndex::DomainId] = std::to_string(node_info_.domain_id_);
  keyexpr_parts[KeyexprIndex::Zid] = zid_;
  keyexpr_parts[KeyexprIndex::Nid] = nid_;
  keyexpr_parts[KeyexprIndex::Id] = id_;
  keyexpr_parts[KeyexprIndex::EntityStr] = entity_to_str.at(type_);
  // An empty namespace from rcl will contain "/" but zenoh does not allow keys with "//".
  // Hence we mangle the empty namespace such that splitting the key
  // will always result in 5 parts.
  keyexpr_parts[KeyexprIndex::Enclave] = mangle_name(node_info_.enclave_);
  keyexpr_parts[KeyexprIndex::Namespace] = mangle_name(node_info_.ns_);
  keyexpr_parts[KeyexprIndex::NodeName] = mangle_name(node_info_.name_);
  // If this entity has a topic info, append it to the token.
  if (topic_info_.has_value()) {
    const auto & topic_info = this->topic_info_.value();
    keyexpr_parts[KeyexprIndex::TopicName] = mangle_name(topic_info.name_);
    keyexpr_parts[KeyexprIndex::TopicType] = mangle_name(topic_info.type_);
    keyexpr_parts[KeyexprIndex::TopicTypeHash] = mangle_name(topic_info.type_hash_);
    keyexpr_parts[KeyexprIndex::TopicQoS] = qos_to_keyexpr(topic_info.qos_);
  }

  for (std::size_t i = 0; i < KEYEXPR_INDEX_MAX + 1; ++i) {
    bool last = false;
    if (!keyexpr_parts[i].empty()) {
      this->liveliness_keyexpr_ += std::move(keyexpr_parts[i]);
    }
    if (i == KEYEXPR_INDEX_MAX || keyexpr_parts[i + 1].empty()) {
      last = true;
    }
    if (last) {
      break;
    }
    // Append the delimiter unless it is the last component.
    this->liveliness_keyexpr_ += KEYEXPR_DELIMITER;
  }

  // Here we hash the complete std::string that comprises the liveliness keyexpression
  // into a GID that is associated with every entity in the system.  This is the GID that will be
  // returned to the RMW layer as necessary.
  simplified_XXH128_hash_t keyexpr_gid =
    simplified_XXH3_128bits(this->liveliness_keyexpr_.c_str(), this->liveliness_keyexpr_.length());
  memcpy(this->gid_.data(), &keyexpr_gid.low64, sizeof(keyexpr_gid.low64));
  memcpy(
    this->gid_.data() + sizeof(keyexpr_gid.low64), &keyexpr_gid.high64,
    sizeof(keyexpr_gid.high64));

  // We also hash the liveliness keyexpression into a size_t that we use to index into our maps.
  this->gid_hash_ = hash_gid(this->gid_);
}

///=============================================================================
std::shared_ptr<Entity> Entity::make(
  zenoh::Id zid,
  const std::string & nid,
  const std::string & id,
  EntityType type,
  NodeInfo node_info,
  std::optional<TopicInfo> topic_info)
{
  if (id.empty()) {
    RCUTILS_SET_ERROR_MSG("Invalid id.");
    return nullptr;
  }
  if (entity_to_str.find(type) == entity_to_str.end()) {
    RCUTILS_SET_ERROR_MSG("Invalid entity type.");
    return nullptr;
  }
  if (node_info.ns_.empty() || node_info.name_.empty()) {
    RCUTILS_SET_ERROR_MSG("Invalid node_info for entity.");
    return nullptr;
  }
  if (type != EntityType::Node && !topic_info.has_value()) {
    RCUTILS_SET_ERROR_MSG("Invalid topic_info for entity.");
    return nullptr;
  }

  return std::make_shared<Entity>(
    Entity{
        std::string(zid.to_string()),
        nid,
        id,
        std::move(type),
        std::move(node_info),
        std::move(topic_info)});
}

///=============================================================================
std::shared_ptr<Entity> Entity::make(std::string_view keyexpr)
{
  std::array<std::string_view, KEYEXPR_INDEX_MAX + 1> parts;
  bool has_empty = false;
  const size_t part_count = split_keyexpr(keyexpr, parts, KEYEXPR_DELIMITER, &has_empty);
  // Every token will contain at least KEYEXPR_INDEX_MIN + 1 parts.
  if (part_count < KEYEXPR_INDEX_MIN + 1) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Received invalid liveliness token with %zu/%d parts: %.*s",
      part_count,
      KEYEXPR_INDEX_MIN + 1,
      static_cast<int>(keyexpr.size()),
      keyexpr.data());
    return nullptr;
  }
  if (has_empty) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Received invalid liveliness token with empty parts: %.*s",
      static_cast<int>(keyexpr.size()),
      keyexpr.data());
    return nullptr;
  }

  if (parts[KeyexprIndex::AdminSpace] != ADMIN_SPACE) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Received liveliness token with invalid admin space.");
    return nullptr;
  }

  // Get the entity, ie NN, MP, MS, SS, SC.
  const std::string_view entity_str = parts[KeyexprIndex::EntityStr];
  const std::optional<EntityType> maybe_entity = parse_entity_type(entity_str);
  if (!maybe_entity.has_value()) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Received liveliness token with invalid entity %.*s.",
      static_cast<int>(entity_str.size()),
      entity_str.data());
    return nullptr;
  }

  const auto maybe_domain_id = str_to_size_t<std::size_t>(parts[KeyexprIndex::DomainId], 0);
  if (!maybe_domain_id.has_value()) {
    RMW_ZENOH_LOG_ERROR_NAMED(
      "rmw_zenoh_cpp",
      "Received liveliness token with invalid domain_id.");
    return nullptr;
  }

  EntityType entity_type = *maybe_entity;
  std::size_t domain_id = *maybe_domain_id;
  std::string zid(parts[KeyexprIndex::Zid]);
  std::string nid(parts[KeyexprIndex::Nid]);
  std::string id(parts[KeyexprIndex::Id]);
  std::string enclave = demangle_sv(parts[KeyexprIndex::Enclave]);
  std::string ns = demangle_sv(parts[KeyexprIndex::Namespace]);
  std::string node_name = demangle_sv(parts[KeyexprIndex::NodeName]);
  std::optional<TopicInfo> topic_info = std::nullopt;

  // Populate topic_info if we have a token for an entity other than a node.
  if (entity_type != EntityType::Node) {
    if (part_count < KEYEXPR_INDEX_MAX + 1) {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "Received liveliness token for non-node entity without required parameters.");
      return nullptr;
    }
    std::optional<rmw_qos_profile_t> qos = keyexpr_to_qos(parts[KeyexprIndex::TopicQoS]);
    if (!qos.has_value()) {
      RMW_ZENOH_LOG_ERROR_NAMED(
        "rmw_zenoh_cpp",
        "Received liveliness token with invalid qos keyexpr");
      return nullptr;
    }
    topic_info = TopicInfo{
      domain_id,
      demangle_sv(parts[KeyexprIndex::TopicName]),
      demangle_sv(parts[KeyexprIndex::TopicType]),
      demangle_sv(parts[KeyexprIndex::TopicTypeHash]),
      std::move(qos.value())
    };
  }

  return std::make_shared<Entity>(
    Entity{
        std::move(zid),
        std::move(nid),
        std::move(id),
        std::move(entity_type),
        NodeInfo{std::move(domain_id), std::move(ns), std::move(node_name), std::move(enclave)},
        std::move(topic_info)});
}

///=============================================================================
std::string Entity::zid() const
{
  return this->zid_;
}

///=============================================================================
std::string Entity::nid() const
{
  return this->nid_;
}

///=============================================================================
std::string Entity::id() const
{
  return this->id_;
}

///=============================================================================
std::size_t Entity::gid_hash() const
{
  return this->gid_hash_;
}

///=============================================================================
EntityType Entity::type() const
{
  return this->type_;
}

std::string Entity::node_namespace() const
{
  return this->node_info_.ns_;
}

std::string Entity::node_name() const
{
  return this->node_info_.name_;
}

std::string Entity::node_enclave() const
{
  return this->node_info_.enclave_;
}

///=============================================================================
NodeInfo Entity::node_info() const
{
  return this->node_info_;
}

///=============================================================================
const std::optional<TopicInfo> & Entity::topic_info() const
{
  return this->topic_info_;
}

///=============================================================================
std::string Entity::liveliness_keyexpr() const
{
  return this->liveliness_keyexpr_;
}

///=============================================================================
std::array<uint8_t, 16> Entity::copy_gid() const
{
  return gid_;
}

///=============================================================================
bool Entity::operator==(const Entity & other) const
{
  return other.gid_hash() == gid_hash_;
}

///=============================================================================
std::string mangle_name(const std::string & input)
{
  std::string output = input;
  std::replace(output.begin(), output.end(), '/', SLASH_REPLACEMENT);
  return output;
}

///=============================================================================
std::string demangle_name(const std::string & input)
{
  return demangle_sv(input);
}
}  // namespace liveliness

///=============================================================================
size_t hash_gid(const std::array<uint8_t, 16> & gid)
{
  uint64_t lo = 0;
  uint64_t hi = 0;
  std::memcpy(&lo, gid.data(), sizeof(lo));
  std::memcpy(&hi, gid.data() + sizeof(lo), sizeof(hi));
  uint64_t h = lo ^ (hi * 0x9e3779b97f4a7c15ULL);
  h ^= h >> 30;
  h *= 0xbf58476d1ce4e5b9ULL;
  h ^= h >> 27;
  h *= 0x94d049bb133111ebULL;
  h ^= h >> 31;
  return static_cast<size_t>(h);
}
}  // namespace rmw_zenoh_cpp
