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

#include "zenoh_utils.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cstring>
#include <limits>
#include <utility>
#include <vector>

#include "attachment_helpers.hpp"
#include "rcpputils/scope_exit.hpp"

#include "rmw/error_handling.h"

namespace rmw_zenoh_cpp
{
///=============================================================================
ZenohQuery::ZenohQuery(
  const zenoh::Query & query,
  std::chrono::nanoseconds::rep received_timestamp)
: query_(query.clone())
{
  received_timestamp_ = received_timestamp;
}

///=============================================================================
std::chrono::nanoseconds::rep ZenohQuery::get_received_timestamp() const
{
  return received_timestamp_;
}

///=============================================================================
const zenoh::Query & ZenohQuery::get_query() const {return query_;}

///=============================================================================
ZenohReply::ZenohReply(
  const zenoh::Reply & reply,
  std::chrono::nanoseconds::rep received_timestamp)
{
  reply_ = reply.clone();
  received_timestamp_ = received_timestamp;
}

///=============================================================================
const zenoh::Reply & ZenohReply::get_sample() const
{
  return reply_.value();
}

///=============================================================================
std::chrono::nanoseconds::rep ZenohReply::get_received_timestamp() const
{
  return received_timestamp_;
}

int64_t get_system_time_in_ns()
{
  auto now = std::chrono::system_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

///=============================================================================
Payload::Payload(const zenoh::Bytes & bytes)
: bytes_(bytes.clone())
{
  // Defer contiguous-view lookup and multi-slice linearization until read time so
  // the Zenoh receive callback avoids extra FFI calls and drops overwritten fragmented
  // frames without allocating or copying.
}

///=============================================================================
std::pair<const uint8_t *, size_t> borrowed_payload_view(
  const zenoh::Bytes & bytes,
  std::vector<uint8_t> & scratch)
{
#if defined(Z_FEATURE_UNSTABLE_API)
  auto view = bytes.get_contiguous_view();
  if (view.has_value()) {
    return {view->len > 0 ? view->data : nullptr, view->len};
  }
#endif
  if (scratch.empty()) {
    scratch = bytes.as_vector();
  }
  return {scratch.empty() ? nullptr : scratch.data(), scratch.size()};
}

///=============================================================================
const uint8_t * Payload::data() const
{
  return data_and_size().first;
}

///=============================================================================
std::pair<const uint8_t *, size_t> Payload::data_and_size() const
{
  return borrowed_payload_view(bytes_, linearized_);
}

///=============================================================================
size_t Payload::size() const
{
  return bytes_.size();
}

///=============================================================================
bool Payload::empty() const
{
  return bytes_.size() == 0;
}

///=============================================================================
void Payload::copy_to(uint8_t * dst, size_t len) const
{
  if (len == 0) {
    return;
  }
#if defined(Z_FEATURE_UNSTABLE_API)
  auto view = bytes_.get_contiguous_view();
  if (view.has_value()) {
    std::memcpy(dst, view->data, len);
    return;
  }
#endif
  if (!linearized_.empty()) {
    std::memcpy(dst, linearized_.data(), len);
    return;
  }
  auto reader = bytes_.reader();
  reader.read(dst, len);
}

///=============================================================================
namespace
{
extern "C" void rcutils_allocator_z_bytes_drop(void * data, void * context)
{
  if (data == nullptr) {
    return;
  }
  auto * allocator = static_cast<rcutils_allocator_t *>(context);
  allocator->deallocate(data, allocator->state);
}
}  // namespace

zenoh::Bytes make_zbytes_from_allocator(
  uint8_t * data,
  size_t len,
  rcutils_allocator_t * allocator)
{
  zenoh::Bytes bytes;
  if (data == nullptr) {
    return bytes;
  }
  if (len == 0) {
    allocator->deallocate(data, allocator->state);
    return bytes;
  }
  if (::z_bytes_from_buf(
      zenoh::interop::as_owned_c_ptr(bytes), data, len,
      &rcutils_allocator_z_bytes_drop, allocator) != Z_OK)
  {
    allocator->deallocate(data, allocator->state);
    return zenoh::Bytes();
  }
  return bytes;
}

///=============================================================================
// Create Layout for provider's memory
// Provider's alignment is 1 (=2^0) bytes as we are going to make only 1-byte aligned allocations
// TODO(yellowhatter): use zenoh_shm_message_size_threshold as base for alignment
ShmContext::ShmContext(size_t msgsize_threshold)
: msgsize_threshold(msgsize_threshold)
{}

bool ShmContext::has_cached_provider() const noexcept
{
  return provider_cached_.load(std::memory_order_acquire);
}

const zenoh::ShmProvider * ShmContext::get_shm_provider(zenoh::Session & session)
{
  if (provider_cached_.load(std::memory_order_acquire)) {
    return &cached_provider_->shm_provider();
  }
  std::lock_guard<std::mutex> lock(provider_mutex_);
  if (provider_cached_.load(std::memory_order_relaxed)) {
    return &cached_provider_->shm_provider();
  }
  auto maybe_provider = session.obtain_shm_provider();
  if (std::holds_alternative<zenoh::SharedShmProvider>(maybe_provider)) {
    cached_provider_.emplace(std::get<zenoh::SharedShmProvider>(std::move(maybe_provider)));
    provider_cached_.store(true, std::memory_order_release);
    return &cached_provider_->shm_provider();
  }
  return nullptr;
}

std::optional<zenoh::ZShmMut> ShmContext::allocate_from_provider(
  const zenoh::ShmProvider & provider,
  size_t size)
{
  auto alloc_result = provider.alloc(size);
  if (std::holds_alternative<zenoh::ZShmMut>(alloc_result)) {
    return std::get<zenoh::ZShmMut>(std::move(alloc_result));
  }
  alloc_result = provider.alloc_gc_defrag(size);
  if (std::holds_alternative<zenoh::ZShmMut>(alloc_result)) {
    return std::get<zenoh::ZShmMut>(std::move(alloc_result));
  }
  return std::nullopt;
}

std::optional<zenoh::ZShmMut> ShmContext::allocate_cached(size_t size) const
{
  if (!provider_cached_.load(std::memory_order_acquire)) {
    return std::nullopt;
  }
  return allocate_from_provider(cached_provider_->shm_provider(), size);
}

std::optional<zenoh::ZShmMut> ShmContext::allocate(zenoh::Session & session, size_t size)
{
  const zenoh::ShmProvider * provider = get_shm_provider(session);
  if (provider == nullptr) {
    return std::nullopt;
  }
  return allocate_from_provider(*provider, size);
}

///=============================================================================
namespace
{
constexpr size_t kPoolMinShift = 6;   // 64 B
constexpr size_t kPoolMaxShift = 26;  // 64 MiB
constexpr size_t kPoolNumClasses = kPoolMaxShift - kPoolMinShift + 1;
constexpr size_t kPoolNumShards = 8;

inline size_t class_for_size(size_t size) noexcept
{
  if (size <= (size_t{1} << kPoolMinShift)) {
    return 0;
  }
  if (size > (size_t{1} << kPoolMaxShift)) {
    return kPoolNumClasses;
  }
#if defined(__GNUC__) || defined(__clang__)
  const int lz =
    __builtin_clzll(static_cast<unsigned long long>(size - 1));  // NOLINT(runtime/int)
  return static_cast<size_t>(sizeof(unsigned long long) * 8 - lz) -  // NOLINT(runtime/int)
         kPoolMinShift;
#else
  size_t shift = kPoolMinShift;
  while ((size_t{1} << shift) < size) {
    ++shift;
  }
  return shift - kPoolMinShift;
#endif
}

inline size_t size_for_class(size_t cls) noexcept
{
  return size_t{1} << (kPoolMinShift + cls);
}

inline size_t thread_shard_index() noexcept
{
  static std::atomic<size_t> next_shard{0};
  thread_local const size_t idx =
    next_shard.fetch_add(1, std::memory_order_relaxed) & (kPoolNumShards - 1);
  return idx;
}
}  // namespace

struct BufferPool::Impl
{
  struct alignas (16) BlockHeader
  {
    Impl * owner;
    size_t capacity;
    uint8_t class_idx;
    uint8_t shard_idx;
  };

  struct alignas (64) Shard
  {
    std::mutex mutex;
    bool alive{true};
    std::array<std::vector<BlockHeader *>, kPoolNumClasses> free_lists;
  };

  explicit Impl(size_t max_size)
  : max_size_(max_size)
  {}

  static uint8_t * data_from_header(BlockHeader * hdr) noexcept
  {
    return reinterpret_cast<uint8_t *>(hdr + 1);
  }

  static BlockHeader * header_from_data(uint8_t * data) noexcept
  {
    return reinterpret_cast<BlockHeader *>(data) - 1;
  }

  bool reserve_budget(size_t cap) noexcept
  {
    size_t cur = total_size_.load(std::memory_order_relaxed);
    while (cur <= max_size_ && cap <= max_size_ - cur) {
      if (total_size_.compare_exchange_weak(
          cur, cur + cap, std::memory_order_relaxed, std::memory_order_relaxed))
      {
        return true;
      }
    }
    return false;
  }

  BlockHeader * steal_exact(size_t cls, size_t skip_shard)
  {
    for (size_t offset = 1; offset < kPoolNumShards; ++offset) {
      const size_t s = (skip_shard + offset) & (kPoolNumShards - 1);
      std::lock_guard<std::mutex> guard(shards_[s].mutex);
      auto & list = shards_[s].free_lists[cls];
      if (!list.empty()) {
        BlockHeader * hdr = list.back();
        list.pop_back();
        return hdr;
      }
    }
    return nullptr;
  }

  void evict_at_least(size_t needed, size_t start_shard)
  {
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    std::vector<BlockHeader *> to_free;
    size_t freed = 0;

    for (size_t c = kPoolNumClasses; c-- > 0 && freed < needed; ) {
      for (size_t offset = 0; offset < kPoolNumShards && freed < needed; ++offset) {
        const size_t s = (start_shard + offset) & (kPoolNumShards - 1);
        std::lock_guard<std::mutex> guard(shards_[s].mutex);
        auto & list = shards_[s].free_lists[c];
        while (!list.empty() && freed < needed) {
          BlockHeader * hdr = list.back();
          list.pop_back();
          freed += hdr->capacity;
          to_free.push_back(hdr);
        }
      }
    }

    if (freed > 0) {
      total_size_.fetch_sub(freed, std::memory_order_relaxed);
      for (BlockHeader * hdr : to_free) {
        allocator.deallocate(hdr, allocator.state);
      }
    }
  }

  BlockHeader * allocate(size_t size)
  {
    if (size == 0 || max_size_ == 0) {
      return nullptr;
    }
    const size_t cls = class_for_size(size);
    if (cls >= kPoolNumClasses) {
      return nullptr;
    }
    const size_t cap = size_for_class(cls);
    if (cap > max_size_) {
      return nullptr;
    }

    const size_t shard_idx = thread_shard_index();
    {
      std::lock_guard<std::mutex> guard(shards_[shard_idx].mutex);
      auto & list = shards_[shard_idx].free_lists[cls];
      if (!list.empty()) {
        BlockHeader * hdr = list.back();
        list.pop_back();
        return hdr;
      }
    }

    if (!reserve_budget(cap)) {
      if (BlockHeader * stolen = steal_exact(cls, shard_idx)) {
        stolen->shard_idx = static_cast<uint8_t>(shard_idx);
        return stolen;
      }
      evict_at_least(cap, shard_idx);
      if (!reserve_budget(cap)) {
        return nullptr;
      }
    }

    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    auto * hdr = static_cast<BlockHeader *>(
      allocator.allocate(sizeof(BlockHeader) + cap, allocator.state));
    if (hdr == nullptr) {
      total_size_.fetch_sub(cap, std::memory_order_relaxed);
      return nullptr;
    }
    hdr->owner = this;
    hdr->capacity = cap;
    hdr->class_idx = static_cast<uint8_t>(cls);
    hdr->shard_idx = static_cast<uint8_t>(shard_idx);
    return hdr;
  }

  void deallocate(BlockHeader * hdr)
  {
    Shard & shard = shards_[hdr->shard_idx];
    {
      std::lock_guard<std::mutex> guard(shard.mutex);
      if (shard.alive) {
        shard.free_lists[hdr->class_idx].push_back(hdr);
        return;
      }
    }
    total_size_.fetch_sub(hdr->capacity, std::memory_order_relaxed);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    allocator.deallocate(hdr, allocator.state);
  }

  void shutdown_and_release()
  {
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    std::vector<BlockHeader *> to_free;
    for (Shard & shard : shards_) {
      std::lock_guard<std::mutex> guard(shard.mutex);
      shard.alive = false;
      for (auto & list : shard.free_lists) {
        for (BlockHeader * hdr : list) {
          to_free.push_back(hdr);
        }
        list.clear();
      }
    }
    for (BlockHeader * hdr : to_free) {
      allocator.deallocate(hdr, allocator.state);
    }
    release();
  }

  void release() noexcept
  {
    if (refcount_.fetch_sub(1, std::memory_order_acq_rel) == 1) {
      delete this;
    }
  }

  size_t max_size_;
  std::atomic<size_t> total_size_{0};
  std::atomic<size_t> refcount_{1};
  std::array<Shard, kPoolNumShards> shards_;
};

void buffer_pool_release_context(void * context)
{
  auto * hdr = static_cast<BufferPool::Impl::BlockHeader *>(context);
  BufferPool::Impl * owner = hdr->owner;
  owner->deallocate(hdr);
  owner->release();
}

namespace
{
extern "C" void buffer_pool_z_bytes_drop(void * data, void * context)
{
  (void)data;
  buffer_pool_release_context(context);
}
}  // namespace

///=============================================================================
BufferPool::BufferPool()
{
  size_t max_size = DEFAULT_MAX_SIZE;
  const char * env_value = nullptr;
  const char * error_str = rcutils_get_env("RMW_ZENOH_BUFFER_POOL_MAX_SIZE_BYTES", &env_value);
  if (error_str != nullptr) {
    RMW_ZENOH_LOG_WARN_NAMED(
      "rmw_zenoh_cpp",
      "Unable to read maximum buffer pool size, falling back to default.");
  } else if (env_value != nullptr && strcmp(env_value, "") != 0) {
    const long long parsed = std::atoll(env_value);  // NOLINT(runtime/int)
    max_size = parsed > 0 ? static_cast<size_t>(parsed) : 0;
  }
  impl_ = new Impl(max_size);
}

///=============================================================================
BufferPool::~BufferPool()
{
  impl_->shutdown_and_release();
}

///=============================================================================
std::optional<BufferPool::Buffer> BufferPool::allocate(size_t size)
{
  Impl::BlockHeader * hdr = impl_->allocate(size);
  if (hdr == nullptr) {
    return std::nullopt;
  }
  return Buffer(Impl::data_from_header(hdr), hdr->capacity);
}

///=============================================================================
void BufferPool::deallocate(BufferPool::Buffer buffer)
{
  if (buffer.data == nullptr) {
    return;
  }
  impl_->deallocate(Impl::header_from_data(buffer.data));
}

///=============================================================================
zenoh::Bytes BufferPool::make_zbytes(BufferPool::Buffer buffer, size_t data_length)
{
  zenoh::Bytes bytes;
  if (buffer.data == nullptr) {
    return bytes;
  }
  if (data_length == 0) {
    deallocate(buffer);
    return bytes;
  }
  Impl::BlockHeader * hdr = Impl::header_from_data(buffer.data);
  impl_->refcount_.fetch_add(1, std::memory_order_relaxed);
  if (::z_bytes_from_buf(
      zenoh::interop::as_owned_c_ptr(bytes), buffer.data, data_length,
      &buffer_pool_z_bytes_drop, hdr) != Z_OK)
  {
    buffer_pool_z_bytes_drop(buffer.data, hdr);
    return zenoh::Bytes();
  }
  return bytes;
}

}  // namespace rmw_zenoh_cpp
