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

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <functional>
#include <mutex>
#include <new>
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
/// Value-stored FIFO queue backed by a lazily-grown ring buffer for KEEP_LAST
/// (depth <= kMaxRingDepth) and a lazily-constructed std::deque otherwise.
/// Avoids libstdc++'s eager std::deque heap allocation when using the ring,
/// and avoids eagerly allocating 1024 slots for rarely-filled deep queues.
template<typename T>
class BoundedQueue final
{
public:
  static constexpr size_t kMaxRingDepth = 1024;
  static constexpr size_t kInitialRingCap = 64;

  BoundedQueue(bool keep_all, size_t depth)
  : keep_all_(keep_all),
    max_depth_(keep_all ? 0 : std::max<size_t>(1, depth)),
    use_ring_(!keep_all && max_depth_ <= kMaxRingDepth)
  {
  }

  bool empty() const noexcept {return count_ == 0;}
  size_t size() const noexcept {return count_;}
  size_t max_depth() const noexcept {return max_depth_;}
  bool keep_all() const noexcept {return keep_all_;}

  bool push_back(T && item, std::optional<T> & evicted)
  {
    bool did_evict = false;
    if (use_ring_) {
      if (count_ == max_depth_) {
        evicted.emplace(std::move(*ring_[head_]));
        ring_[head_].reset();
        head_ = (head_ + 1 == ring_.size()) ? 0 : head_ + 1;
        --count_;
        did_evict = true;
      } else if (count_ == ring_.size()) {
        grow_ring();
      }
      ring_[tail_].emplace(std::move(item));
      tail_ = (tail_ + 1 == ring_.size()) ? 0 : tail_ + 1;
      ++count_;
      return did_evict;
    }
    if (!deque_.has_value()) {
      deque_.emplace();
    }
    if (!keep_all_ && count_ >= max_depth_) {
      evicted.emplace(std::move(deque_->front()));
      deque_->pop_front();
      --count_;
      did_evict = true;
    }
    deque_->emplace_back(std::move(item));
    ++count_;
    return did_evict;
  }

  void pop_front(std::optional<T> & out)
  {
    if (use_ring_) {
      out.emplace(std::move(*ring_[head_]));
      ring_[head_].reset();
      head_ = (head_ + 1 == ring_.size()) ? 0 : head_ + 1;
      --count_;
      return;
    }
    out.emplace(std::move(deque_->front()));
    deque_->pop_front();
    --count_;
  }

  T pop_front()
  {
    if (use_ring_) {
      T item = std::move(*ring_[head_]);
      ring_[head_].reset();
      head_ = (head_ + 1 == ring_.size()) ? 0 : head_ + 1;
      --count_;
      return item;
    }
    T item = std::move(deque_->front());
    deque_->pop_front();
    --count_;
    return item;
  }

  void push_front_if_room(T && item)
  {
    if (use_ring_) {
      if (count_ >= max_depth_) {
        return;
      }
      if (count_ == ring_.size()) {
        grow_ring();
      }
      head_ = (head_ == 0) ? (ring_.size() - 1) : (head_ - 1);
      ring_[head_].emplace(std::move(item));
      ++count_;
      return;
    }
    if (!keep_all_ && count_ >= max_depth_) {
      return;
    }
    if (!deque_.has_value()) {
      deque_.emplace();
    }
    deque_->emplace_front(std::move(item));
    ++count_;
  }

private:
  void grow_ring()
  {
    const size_t old_cap = ring_.size();
    const size_t new_cap = (old_cap == 0) ?
      std::min(max_depth_, kInitialRingCap) :
      std::min(max_depth_, old_cap * 2);
    std::vector<std::optional<T>> next(new_cap);
    for (size_t i = 0; i < count_; ++i) {
      const size_t idx = (head_ + i >= old_cap) ? (head_ + i - old_cap) : (head_ + i);
      next[i].emplace(std::move(*ring_[idx]));
      ring_[idx].reset();
    }
    ring_ = std::move(next);
    head_ = 0;
    tail_ = (count_ == new_cap) ? 0 : count_;
  }

  bool keep_all_;
  size_t max_depth_;
  bool use_ring_;
  std::vector<std::optional<T>> ring_;
  size_t head_{0};
  size_t tail_{0};
  size_t count_{0};
  std::optional<std::deque<T>> deque_;
};

///=============================================================================
// A class to store the replies to service requests.
// Stores the owned zenoh-c struct directly so moves use z_reply_take() instead of
// zenoh::Owned's move path, which calls z_reply_take_from_loaned() on every move.
class ZenohReply final
{
public:
  ZenohReply(const zenoh::Reply & reply, std::chrono::nanoseconds::rep received_timestamp);

  ZenohReply(ZenohReply && other) noexcept
  : received_timestamp_(other.received_timestamp_),
    owned_(other.owned_)
  {
    if (other.owned_) {
      ::z_reply_take(&reply_, ::z_move(other.reply_));
      other.owned_ = false;
    }
  }

  ZenohReply & operator=(ZenohReply && other) noexcept
  {
    if (this != &other) {
      if (owned_) {
        ::z_reply_drop(::z_move(reply_));
        owned_ = false;
      }
      if (other.owned_) {
        ::z_reply_take(&reply_, ::z_move(other.reply_));
        other.owned_ = false;
        owned_ = true;
      }
      received_timestamp_ = other.received_timestamp_;
    }
    return *this;
  }

  ZenohReply(const ZenohReply &) = delete;
  ZenohReply & operator=(const ZenohReply &) = delete;

  ~ZenohReply() noexcept
  {
    if (owned_) {
      ::z_reply_drop(::z_move(reply_));
    }
  }

  const zenoh::Reply & get_sample() const noexcept
  {
    return zenoh::interop::as_owned_cpp_ref<zenoh::Reply>(::z_reply_loan(&reply_));
  }

  std::chrono::nanoseconds::rep get_received_timestamp() const noexcept
  {
    return received_timestamp_;
  }

private:
  ::z_owned_reply_t reply_;
  std::chrono::nanoseconds::rep received_timestamp_{0};
  bool owned_{false};
};

// A class to store the queries made by clients.
// Stores the owned zenoh-c struct directly so moves use z_query_take() instead of
// zenoh::Owned's move path, which calls z_query_take_from_loaned() on every move.
///=============================================================================
class ZenohQuery final
{
public:
  ZenohQuery(const zenoh::Query & query, std::chrono::nanoseconds::rep received_timestamp);

  ZenohQuery(ZenohQuery && other) noexcept
  : received_timestamp_(other.received_timestamp_),
    owned_(other.owned_)
  {
    if (other.owned_) {
      ::z_query_take(&query_, ::z_move(other.query_));
      other.owned_ = false;
    }
  }

  ZenohQuery & operator=(ZenohQuery && other) noexcept
  {
    if (this != &other) {
      if (owned_) {
        ::z_query_drop(::z_move(query_));
        owned_ = false;
      }
      if (other.owned_) {
        ::z_query_take(&query_, ::z_move(other.query_));
        other.owned_ = false;
        owned_ = true;
      }
      received_timestamp_ = other.received_timestamp_;
    }
    return *this;
  }

  ZenohQuery(const ZenohQuery &) = delete;
  ZenohQuery & operator=(const ZenohQuery &) = delete;

  ~ZenohQuery() noexcept
  {
    if (owned_) {
      ::z_query_drop(::z_move(query_));
    }
  }

  const zenoh::Query & get_query() const noexcept
  {
    return zenoh::interop::as_owned_cpp_ref<zenoh::Query>(::z_query_loan(&query_));
  }

  std::chrono::nanoseconds::rep get_received_timestamp() const noexcept
  {
    return received_timestamp_;
  }

private:
  ::z_owned_query_t query_;
  std::chrono::nanoseconds::rep received_timestamp_{0};
  bool owned_{false};
};

///=============================================================================
inline int64_t get_system_time_in_ns() noexcept
{
  auto now = std::chrono::system_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

/// Payloads at or below this threshold serialize into a stack buffer and use
/// z_bytes_copy_from_buf() instead of paying BufferPool shard + FFI drop overhead.
constexpr size_t kSmallMessageStackThreshold = 512;

/// Native-endianness CDR encapsulation header (4 bytes).
#if defined(__BYTE_ORDER__) && defined(__ORDER_BIG_ENDIAN__) && \
  (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
constexpr std::array<uint8_t, 4> kNativeCdrHeader = {0x00, 0x00, 0x00, 0x00};
#else
constexpr std::array<uint8_t, 4> kNativeCdrHeader = {0x00, 0x01, 0x00, 0x00};
#endif

inline bool is_native_cdr_header(const uint8_t * data, size_t len) noexcept
{
  return data != nullptr && len >= 4 &&
         data[0] == kNativeCdrHeader[0] && data[1] == kNativeCdrHeader[1];
}

///=============================================================================
/// Return a thread-local reusable scratch buffer for linearizing fragmented
/// Zenoh payloads during deserialization (avoids per-message heap/mmap churn).
std::vector<uint8_t> & thread_local_deser_scratch();

/// Return a contiguous view into `bytes` without cloning or copying when possible;
/// for fragmented payloads, read into `scratch` (reusing its existing capacity).
std::pair<const uint8_t *, size_t> borrowed_payload_view(
  const zenoh::Bytes & bytes,
  std::vector<uint8_t> & scratch);

///=============================================================================
class Payload final
{
public:
  explicit Payload(const zenoh::Bytes & bytes);

  Payload(Payload &&) = default;
  Payload & operator=(Payload &&) = default;
  Payload(const Payload &) = delete;
  Payload & operator=(const Payload &) = delete;

  ~Payload() = default;

  const zenoh::Bytes & bytes() const noexcept {return bytes_;}

  std::pair<const uint8_t *, size_t> data_and_size(std::vector<uint8_t> & scratch) const
  {
    return borrowed_payload_view(bytes_, scratch);
  }

  size_t size() const {return bytes_.size();}

  bool empty() const {return bytes_.size() == 0;}

  void copy_to(uint8_t * dst, size_t len) const;

private:
  zenoh::Bytes bytes_;
};

/// Copy `data[0..len)` directly into a newly owned `zenoh::Bytes`.
zenoh::Bytes make_zbytes_copy(const uint8_t * data, size_t len);

/// Wrap an allocator-owned buffer into `zenoh::Bytes` without retaining a raw
/// pointer into `rmw_context_t` (safe past context destruction).
zenoh::Bytes make_zbytes_from_allocator(
  uint8_t * data,
  size_t len,
  rcutils_allocator_t * allocator);

/// Wrap a buffer allocated via `::operator new(n, std::align_val_t(8))`.
zenoh::Bytes make_zbytes_from_aligned_heap(uint8_t * data, size_t len);

/// Prepend the 4-byte native-endian CDR encapsulation header to `data_bytes`
/// without copying `data_bytes` (preserving SHM / alignment of slice 1).
zenoh::Bytes wrap_plain_loaned_payload(zenoh::Bytes && data_bytes);

///=============================================================================
struct ShmContext
{
  size_t msgsize_threshold;
  const bool init_eager;

  explicit ShmContext(size_t msgsize_threshold, size_t pool_size = 0, bool init_eager = false);

  ShmContext(const ShmContext &) = delete;
  ShmContext & operator=(const ShmContext &) = delete;

  bool has_cached_provider() const noexcept
  {
    return provider_cached_.load(std::memory_order_acquire);
  }

  const zenoh::ShmProvider * get_shm_provider(
    zenoh::Session & session,
    bool blocking = false);

  std::optional<zenoh::ZShmMut> allocate_cached(size_t size) const;

  std::optional<zenoh::ZShmMut> allocate(zenoh::Session & session, size_t size);

  /// Allocate an 8-byte-aligned SHM buffer for loaned plain ROS messages from a
  /// lazily initialized PosixShmProvider (returns nullopt if unavailable/full).
  std::optional<zenoh::ZShmMut> allocate_aligned_for_loan(size_t size);

  static std::optional<zenoh::ZShmMut> allocate_from_provider(
    const zenoh::ShmProvider & provider,
    size_t size);

private:
  static std::optional<zenoh::ZShmMut> allocate_aligned_from_provider(
    const zenoh::ShmProvider & provider,
    size_t size,
    zenoh::AllocAlignment alignment);

  size_t loan_pool_size_;
  std::atomic<bool> provider_cached_{false};
  std::mutex provider_mutex_;
  std::optional<zenoh::SharedShmProvider> cached_provider_;

  std::atomic<uint8_t> loan_provider_state_{0};  // 0 = uninit, 1 = ready, 2 = failed
  std::mutex loan_provider_mutex_;
  std::optional<zenoh::PosixShmProvider> loan_provider_;
};

/// One provider per raw image publisher. Zenoh owns the lifetime of each sent frame.
class ImageShmPool
{
public:
  explicit ImageShmPool(size_t bytes, bool init_eager = false);

  std::optional<zenoh::ZShmMut> allocate(size_t size);

private:
  void init_provider();
  const size_t bytes_;
  std::once_flag init_;
  std::optional<zenoh::PosixShmProvider> provider_;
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

  /// Single-publisher pool for frames when the session has SHM disabled.
  explicit BufferPool(size_t image_pool_bytes);

  ~BufferPool();

  BufferPool(const BufferPool &) = delete;
  BufferPool & operator=(const BufferPool &) = delete;

  std::optional<Buffer> allocate(size_t size);

  void deallocate(Buffer buffer);

  /// Transfer ownership of `buffer` to `zenoh::Bytes` using an intrusive header deleter
  /// (per-shard in-flight refcount, lock-free remote push on drop, safe past destruction).
  zenoh::Bytes make_zbytes(Buffer buffer, size_t data_length);

private:
  struct Impl;
  friend void buffer_pool_release_context(void * context);
  Impl * impl_;
  // Default maximum total capacity retained by the pool (8 MiB).
  static constexpr size_t DEFAULT_MAX_SIZE = 8 * 1024 * 1024;
};
}  // namespace rmw_zenoh_cpp

#endif  // DETAIL__ZENOH_UTILS_HPP_
