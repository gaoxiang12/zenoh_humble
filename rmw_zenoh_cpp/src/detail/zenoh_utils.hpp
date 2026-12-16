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

#ifndef DETAIL__ZENOH_UTILS_HPP_
#define DETAIL__ZENOH_UTILS_HPP_

#include <zenoh.hxx>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <mutex>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

#include "rcutils/allocator.h"
#include "rcutils/env.h"
#include "rmw/types.h"
#include "logging_macros.hpp"

namespace rmw_zenoh_cpp
{
///=============================================================================
// A class to store the replies to service requests.
class ZenohReply final
{
public:
  ZenohReply(const zenoh::Reply & reply, std::chrono::nanoseconds::rep received_timestamp);

  ~ZenohReply() = default;

  const zenoh::Reply & get_sample() const;

  std::chrono::nanoseconds::rep get_received_timestamp() const;

private:
  std::optional<zenoh::Reply> reply_;
  std::chrono::nanoseconds::rep received_timestamp_;
};

// A class to store the queries made by clients.
///=============================================================================
class ZenohQuery final
{
public:
  ZenohQuery(const zenoh::Query & query, std::chrono::nanoseconds::rep received_timestamp);

  ~ZenohQuery() = default;

  const zenoh::Query & get_query() const;

  std::chrono::nanoseconds::rep get_received_timestamp() const;

private:
  zenoh::Query query_;
  std::chrono::nanoseconds::rep received_timestamp_;
};

///=============================================================================
int64_t get_system_time_in_ns();

///=============================================================================
class Payload
{
public:
  explicit Payload(const zenoh::Bytes & bytes);

  Payload(Payload &&) = default;
  Payload & operator=(Payload &&) = default;
  Payload(const Payload &) = delete;
  Payload & operator=(const Payload &) = delete;

  ~Payload() = default;

  const uint8_t * data() const;

  std::pair<const uint8_t *, size_t> data_and_size() const;

  size_t size() const;

  bool empty() const;

  void copy_to(uint8_t * dst, size_t len) const;

private:
  zenoh::Bytes bytes_;
  mutable std::vector<uint8_t> linearized_;
};

/// Return a contiguous view into `bytes` without cloning or copying when possible;
/// for fragmented payloads, linearize into `scratch`.
std::pair<const uint8_t *, size_t> borrowed_payload_view(
  const zenoh::Bytes & bytes,
  std::vector<uint8_t> & scratch);

/// Wrap an allocator-owned buffer into `zenoh::Bytes` without allocating a C++ closure wrapper.
zenoh::Bytes make_zbytes_from_allocator(
  uint8_t * data,
  size_t len,
  rcutils_allocator_t * allocator);

///=============================================================================
struct ShmContext
{
  size_t msgsize_threshold;

  explicit ShmContext(size_t msgsize_threshold);

  ShmContext(const ShmContext &) = delete;
  ShmContext & operator=(const ShmContext &) = delete;

  bool has_cached_provider() const noexcept;

  const zenoh::ShmProvider * get_shm_provider(zenoh::Session & session);

  std::optional<zenoh::ZShmMut> allocate_cached(size_t size) const;

  std::optional<zenoh::ZShmMut> allocate(zenoh::Session & session, size_t size);

private:
  static std::optional<zenoh::ZShmMut> allocate_from_provider(
    const zenoh::ShmProvider & provider,
    size_t size);

  std::atomic<bool> provider_cached_{false};
  std::mutex provider_mutex_;
  std::optional<zenoh::SharedShmProvider> cached_provider_;
};

///=============================================================================
class BufferPool
{
public:
  class Buffer
  {
    friend class BufferPool;

public:
    uint8_t * data;
    size_t size;

private:
    Buffer(uint8_t * data_ptr, size_t size_val)
    : data(data_ptr), size(size_val) {}
  };

  BufferPool();

  ~BufferPool();

  BufferPool(const BufferPool &) = delete;
  BufferPool & operator=(const BufferPool &) = delete;

  std::optional<Buffer> allocate(size_t size);

  void deallocate(Buffer buffer);

  /// Transfer ownership of `buffer` to `zenoh::Bytes` using an intrusive header deleter
  /// (no extra heap allocation for a closure wrapper; safe past `BufferPool` destruction).
  zenoh::Bytes make_zbytes(Buffer buffer, size_t data_length);

private:
  struct Impl;
  friend void buffer_pool_release_context(void * context);
  Impl * impl_;
  // NOTE(fuzzypixelz): Pooled buffers are recycled with the expectation that they would reside in
  // cache, thus this value should be comparable to the size of a modern CPU cache. The default
  // value (8 MiB) is relatively conservative as CPU cache sizes range from a few MiB to a few
  // hundred MiB.
  static constexpr size_t DEFAULT_MAX_SIZE = 8 * 1024 * 1024;
};
}  // namespace rmw_zenoh_cpp

#endif  // DETAIL__ZENOH_UTILS_HPP_
