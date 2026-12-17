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
#include <new>
#include <utility>
#include <vector>

#include "attachment_helpers.hpp"
#include "zenoh_config.hpp"

namespace rmw_zenoh_cpp
{
///=============================================================================
ZenohQuery::ZenohQuery(
  const zenoh::Query & query,
  std::chrono::nanoseconds::rep received_timestamp)
: received_timestamp_(received_timestamp),
  owned_(true)
{
  ::z_query_clone(&query_, zenoh::interop::as_loaned_c_ptr(query));
}

///=============================================================================
ZenohReply::ZenohReply(
  const zenoh::Reply & reply,
  std::chrono::nanoseconds::rep received_timestamp)
: received_timestamp_(received_timestamp),
  owned_(true)
{
  ::z_reply_clone(&reply_, zenoh::interop::as_loaned_c_ptr(reply));
}

///=============================================================================
std::vector<uint8_t> & thread_local_deser_scratch()
{
  thread_local std::vector<uint8_t> scratch;
  return scratch;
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
  const size_t len = bytes.size();
  if (len == 0) {
    return {nullptr, 0};
  }
  scratch.resize(len);
  auto reader = bytes.reader();
  const size_t read_bytes = reader.read(scratch.data(), len);
  return {read_bytes > 0 ? scratch.data() : nullptr, read_bytes};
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
  auto reader = bytes_.reader();
  reader.read(dst, len);
}

///=============================================================================
zenoh::Bytes make_zbytes_copy(const uint8_t * data, size_t len)
{
  zenoh::Bytes bytes;
  if (data == nullptr || len == 0) {
    return bytes;
  }
  if (::z_bytes_copy_from_buf(zenoh::interop::as_owned_c_ptr(bytes), data, len) != Z_OK) {
    return zenoh::Bytes();
  }
  return bytes;
}

///=============================================================================
namespace
{
extern "C" void default_allocator_z_bytes_drop(void * data, void * context)
{
  (void)context;
  if (data == nullptr) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  allocator.deallocate(data, allocator.state);
}

extern "C" void custom_allocator_z_bytes_drop(void * data, void * context)
{
  auto * owned_alloc = static_cast<rcutils_allocator_t *>(context);
  if (data != nullptr && owned_alloc != nullptr) {
    owned_alloc->deallocate(data, owned_alloc->state);
  }
  delete owned_alloc;
}

extern "C" void aligned_heap_z_bytes_drop(void * data, void * context)
{
  (void)context;
  if (data != nullptr) {
    ::operator delete(data, std::align_val_t(8));
  }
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
  const rcutils_allocator_t def = rcutils_get_default_allocator();
  if (allocator->deallocate == def.deallocate && allocator->state == def.state) {
    if (::z_bytes_from_buf(
        zenoh::interop::as_owned_c_ptr(bytes), data, len,
        &default_allocator_z_bytes_drop, nullptr) != Z_OK)
    {
      allocator->deallocate(data, allocator->state);
      return zenoh::Bytes();
    }
    return bytes;
  }
  auto * owned_alloc = new (std::nothrow) rcutils_allocator_t(*allocator);
  if (owned_alloc == nullptr) {
    allocator->deallocate(data, allocator->state);
    return zenoh::Bytes();
  }
  if (::z_bytes_from_buf(
      zenoh::interop::as_owned_c_ptr(bytes), data, len,
      &custom_allocator_z_bytes_drop, owned_alloc) != Z_OK)
  {
    delete owned_alloc;
    allocator->deallocate(data, allocator->state);
    return zenoh::Bytes();
  }
  return bytes;
}

zenoh::Bytes make_zbytes_from_aligned_heap(uint8_t * data, size_t len)
{
  zenoh::Bytes bytes;
  if (data == nullptr) {
    return bytes;
  }
  if (len == 0) {
    ::operator delete(data, std::align_val_t(8));
    return bytes;
  }
  if (::z_bytes_from_buf(
      zenoh::interop::as_owned_c_ptr(bytes), data, len,
      &aligned_heap_z_bytes_drop, nullptr) != Z_OK)
  {
    ::operator delete(data, std::align_val_t(8));
    return zenoh::Bytes();
  }
  return bytes;
}

zenoh::Bytes wrap_plain_loaned_payload(zenoh::Bytes && data_bytes)
{
  zenoh::Bytes::Writer writer;
  zenoh::ZResult res = Z_OK;
  writer.write_all(kNativeCdrHeader.data(), kNativeCdrHeader.size(), &res);
  if (res != Z_OK) {
    return zenoh::Bytes();
  }
  writer.append(std::move(data_bytes), &res);
  if (res != Z_OK) {
    return zenoh::Bytes();
  }
  zenoh::Bytes out = std::move(writer).finish();
  return out;
}

///=============================================================================
ShmContext::ShmContext(size_t msgsize_threshold, size_t pool_size, bool init_eager)
: msgsize_threshold(msgsize_threshold), init_eager(init_eager)
{
  constexpr size_t kDefaultLoanPoolSize = 48ULL * 1024ULL * 1024ULL;
  if (const auto override_size = zenoh_loaned_shm_pool_size()) {
    loan_pool_size_ = *override_size;
  } else {
    loan_pool_size_ = pool_size > 0 ? pool_size : kDefaultLoanPoolSize;
  }
}

const zenoh::ShmProvider * ShmContext::get_shm_provider(
  zenoh::Session & session,
  bool blocking)
{
  if (provider_cached_.load(std::memory_order_acquire)) {
    return &cached_provider_->shm_provider();
  }
  std::lock_guard<std::mutex> lock(provider_mutex_);
  if (provider_cached_.load(std::memory_order_relaxed)) {
    return &cached_provider_->shm_provider();
  }
  auto maybe_provider = session.obtain_shm_provider(blocking);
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
  if (!std::holds_alternative<zenoh::AllocError>(alloc_result)) {
    return std::nullopt;
  }
  alloc_result = provider.alloc_gc(size);
  if (std::holds_alternative<zenoh::ZShmMut>(alloc_result)) {
    return std::get<zenoh::ZShmMut>(std::move(alloc_result));
  }
  if (!std::holds_alternative<zenoh::AllocError>(alloc_result)) {
    return std::nullopt;
  }
  alloc_result = provider.alloc_gc_defrag(size);
  if (std::holds_alternative<zenoh::ZShmMut>(alloc_result)) {
    return std::get<zenoh::ZShmMut>(std::move(alloc_result));
  }
  return std::nullopt;
}

std::optional<zenoh::ZShmMut> ShmContext::allocate_aligned_from_provider(
  const zenoh::ShmProvider & provider,
  size_t size,
  zenoh::AllocAlignment alignment)
{
  auto alloc_result = provider.alloc(size, alignment);
  if (std::holds_alternative<zenoh::ZShmMut>(alloc_result)) {
    return std::get<zenoh::ZShmMut>(std::move(alloc_result));
  }
  if (!std::holds_alternative<zenoh::AllocError>(alloc_result)) {
    return std::nullopt;
  }
  alloc_result = provider.alloc_gc(size, alignment);
  if (std::holds_alternative<zenoh::ZShmMut>(alloc_result)) {
    return std::get<zenoh::ZShmMut>(std::move(alloc_result));
  }
  if (!std::holds_alternative<zenoh::AllocError>(alloc_result)) {
    return std::nullopt;
  }
  alloc_result = provider.alloc_gc_defrag(size, alignment);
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
  const zenoh::ShmProvider * provider = get_shm_provider(session, false);
  if (provider == nullptr) {
    return std::nullopt;
  }
  return allocate_from_provider(*provider, size);
}

std::optional<zenoh::ZShmMut> ShmContext::allocate_aligned_for_loan(size_t size)
{
  if (size == 0 || size < msgsize_threshold) {
    return std::nullopt;
  }
  uint8_t state = loan_provider_state_.load(std::memory_order_acquire);
  if (state == 0) {
    std::lock_guard<std::mutex> lock(loan_provider_mutex_);
    state = loan_provider_state_.load(std::memory_order_relaxed);
    if (state == 0) {
      zenoh::ZResult err = Z_OK;
      const size_t aligned_pool_size = (loan_pool_size_ + 7u) & ~size_t{7u};
      zenoh::MemoryLayout layout(aligned_pool_size, ALIGN_8_BYTES, &err);
      if (err == Z_OK) {
        zenoh::PosixShmProvider prov(std::move(layout), &err);
        if (err == Z_OK) {
          loan_provider_.emplace(std::move(prov));
          loan_provider_state_.store(1, std::memory_order_release);
          state = 1;
        }
      }
      if (state != 1) {
        loan_provider_state_.store(2, std::memory_order_release);
        return std::nullopt;
      }
    }
  }
  if (state != 1) {
    return std::nullopt;
  }
  return allocate_aligned_from_provider(*loan_provider_, size, ALIGN_8_BYTES);
}

ImageShmPool::ImageShmPool(size_t bytes, bool init_eager)
: bytes_(bytes)
{
  if (init_eager) {
    init_provider();
  }
}

void ImageShmPool::init_provider()
{
  std::call_once(
    init_, [this]() {
      zenoh::ZResult result = Z_OK;
      provider_.emplace(bytes_, &result);
      if (result != Z_OK) {
        provider_.reset();
        RMW_ZENOH_LOG_WARN_NAMED(
          "rmw_zenoh_cpp", "Cannot create %zu-byte image SHM pool, using heap.", bytes_);
      }
    });
}

std::optional<zenoh::ZShmMut> ImageShmPool::allocate(size_t size)
{
  if (size == 0 || size > bytes_) {
    return std::nullopt;
  }
  init_provider();
  if (!provider_) {
    return std::nullopt;
  }
  return ShmContext::allocate_from_provider(*provider_, size);
}

///=============================================================================
namespace
{
// Size classes for total allocation bytes (sizeof(BlockHeader) + usable capacity):
//   class 0: 64 B, class 1: 128 B
//   for each msb in [7..25]: 1.5 * 2^msb and 2 * 2^msb (192, 256, 384, 512, ..., 64 MiB).
// Keeps total allocation sizes aligned to pages/allocator bins and bounds internal
// fragmentation to <= 1.5x for allocations above 128 B.
constexpr size_t kPoolMaxTotal = size_t{1} << 26;  // 64 MiB
constexpr size_t kPoolNumClasses = 2 + (25 - 7 + 1) * 2;  // 40
constexpr size_t kPoolNumShards = 8;

inline size_t class_for_total(size_t needed) noexcept
{
  if (needed <= 64) {
    return 0;
  }
  if (needed <= 128) {
    return 1;
  }
  if (needed > kPoolMaxTotal) {
    return kPoolNumClasses;
  }
#if defined(__GNUC__) || defined(__clang__)
  const size_t msb = static_cast<size_t>(
    sizeof(unsigned long long) * 8 - 1 -  // NOLINT(runtime/int)
    __builtin_clzll(static_cast<unsigned long long>(needed - 1)));  // NOLINT(runtime/int)
#else
  size_t msb = 7;
  while ((size_t{1} << (msb + 1)) < needed) {
    ++msb;
  }
#endif
  const size_t half = size_t{3} << (msb - 1);
  return 2 + (msb - 7) * 2 + (needed <= half ? 0 : 1);
}

inline size_t total_for_class(size_t cls) noexcept
{
  if (cls == 0) {
    return 64;
  }
  if (cls == 1) {
    return 128;
  }
  const size_t msb = 7 + (cls - 2) / 2;
  return ((cls - 2) & 1u) == 0 ? (size_t{3} << (msb - 1)) : (size_t{1} << (msb + 1));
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
    BlockHeader * next;
    size_t capacity;
    uint8_t class_idx;
    uint8_t shard_idx;
  };
  static_assert(sizeof(BlockHeader) == 32, "BlockHeader expected to be 32 bytes");

  struct alignas (64) Shard
  {
    std::mutex mutex;
    std::array<BlockHeader *, kPoolNumClasses> local_free{};
    alignas(64) std::atomic<bool> alive_atomic;
    // Starts at 1 for the BufferPool owner's reference; each in-flight z_bytes
    // adds 1. Whoever drops in_flight from 1 to 0 uniquely owns final drain.
    std::atomic<size_t> in_flight{1};
    std::array<std::atomic<BlockHeader *>, kPoolNumClasses> remote_free;

    Shard()
      : alive_atomic(true)
    {
      for (auto & head : remote_free) {
        head.store(nullptr, std::memory_order_relaxed);
      }
    }
  };

  explicit Impl(size_t max_size, bool single_publisher = false)
  : max_size_(max_size), single_publisher_(single_publisher)
  {}

  static uint8_t * data_from_header(BlockHeader * hdr) noexcept
  {
    return reinterpret_cast<uint8_t *>(hdr + 1);
  }

  static BlockHeader * header_from_data(uint8_t * data) noexcept
  {
    return reinterpret_cast<BlockHeader *>(data) - 1;
  }

  static void push_remote(Shard & shard, BlockHeader * hdr) noexcept
  {
    auto & head = shard.remote_free[hdr->class_idx];
    BlockHeader * old_head = head.load(std::memory_order_relaxed);
    do {
      hdr->next = old_head;
    } while (!head.compare_exchange_weak(
      old_head, hdr, std::memory_order_release, std::memory_order_relaxed));
  }

  // Caller must hold shard.mutex (or uniquely own shard after in_flight hits 0).
  static BlockHeader * pop_shard_class_locked(Shard & shard, size_t cls) noexcept
  {
    BlockHeader * hdr = shard.local_free[cls];
    if (hdr != nullptr) {
      shard.local_free[cls] = hdr->next;
      hdr->next = nullptr;
      return hdr;
    }
    if (shard.remote_free[cls].load(std::memory_order_relaxed) == nullptr) {
      return nullptr;
    }
    // Drain the entire stack via exchange(nullptr) — ABA-free with push-only CAS.
    BlockHeader * batch = shard.remote_free[cls].exchange(nullptr, std::memory_order_acq_rel);
    if (batch == nullptr) {
      return nullptr;
    }
    shard.local_free[cls] = batch->next;
    batch->next = nullptr;
    return batch;
  }

  static void free_list_chain(BlockHeader * head, const rcutils_allocator_t & allocator) noexcept
  {
    while (head != nullptr) {
      BlockHeader * next = head->next;
      allocator.deallocate(head, allocator.state);
      head = next;
    }
  }

  static void drain_all_uncontended(Shard & shard, const rcutils_allocator_t & allocator) noexcept
  {
    for (size_t c = 0; c < kPoolNumClasses; ++c) {
      free_list_chain(shard.local_free[c], allocator);
      shard.local_free[c] = nullptr;
      BlockHeader * remote = shard.remote_free[c].exchange(nullptr, std::memory_order_acq_rel);
      free_list_chain(remote, allocator);
    }
  }

  bool reserve_budget(size_t total_bytes) noexcept
  {
    size_t cur = total_size_.load(std::memory_order_relaxed);
    while (cur <= max_size_ && total_bytes <= max_size_ - cur) {
      if (total_size_.compare_exchange_weak(
          cur, cur + total_bytes, std::memory_order_relaxed, std::memory_order_relaxed))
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
      if (BlockHeader * hdr = pop_shard_class_locked(shards_[s], cls)) {
        return hdr;
      }
    }
    return nullptr;
  }

  void evict_at_least(size_t needed, size_t start_shard)
  {
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    constexpr size_t kBatchCap = 64;
    std::array<BlockHeader *, kBatchCap> batch;
    size_t batch_len = 0;
    size_t freed = 0;

    auto flush_batch = [&]() {
        if (batch_len == 0) {
          return;
        }
        size_t batch_bytes = 0;
        for (size_t i = 0; i < batch_len; ++i) {
          batch_bytes += batch[i]->capacity + sizeof(BlockHeader);
          allocator.deallocate(batch[i], allocator.state);
        }
        total_size_.fetch_sub(batch_bytes, std::memory_order_relaxed);
        batch_len = 0;
      };

    // A full camera pool normally has all frames in flight. Scan its free lists
    // under one lock and free detached blocks outside the lock on format changes.
    if (single_publisher_) {
      Shard & shard = shards_[start_shard];
      size_t c = kPoolNumClasses;
      while (c > 0 && freed < needed) {
        {
          std::lock_guard<std::mutex> guard(shard.mutex);
          while (c > 0 && freed < needed && batch_len < kBatchCap) {
            if (BlockHeader * hdr = pop_shard_class_locked(shard, c - 1)) {
              freed += hdr->capacity + sizeof(BlockHeader);
              batch[batch_len++] = hdr;
            } else {
              --c;
            }
          }
        }
        flush_batch();
      }
      return;
    }
    for (size_t c = kPoolNumClasses; c-- > 0 && freed < needed; ) {
      for (size_t offset = 0; offset < kPoolNumShards && freed < needed; ++offset) {
        const size_t s = (start_shard + offset) & (kPoolNumShards - 1);
        while (freed < needed) {
          {
            std::lock_guard<std::mutex> guard(shards_[s].mutex);
            while (freed < needed && batch_len < kBatchCap) {
              BlockHeader * hdr = pop_shard_class_locked(shards_[s], c);
              if (hdr == nullptr) {
                break;
              }
              freed += hdr->capacity + sizeof(BlockHeader);
              batch[batch_len++] = hdr;
            }
          }
          if (batch_len == kBatchCap) {
            flush_batch();
          } else {
            break;
          }
        }
      }
    }
    flush_batch();
  }

  BlockHeader * allocate(size_t size)
  {
    if (size == 0 || max_size_ == 0 || size > kPoolMaxTotal - sizeof(BlockHeader)) {
      return nullptr;
    }
    const size_t cls = class_for_total(size + sizeof(BlockHeader));
    if (cls >= kPoolNumClasses) {
      return nullptr;
    }
    const size_t total_bytes = total_for_class(cls);
    // Avoid letting a single huge frame evict the entire pool for small messages.
    if (total_bytes > max_size_ ||
      (!single_publisher_ && max_size_ >= 65536 && total_bytes > max_size_ / 2))
    {
      return nullptr;
    }
    const size_t cap = total_bytes - sizeof(BlockHeader);

    // A camera may move between executor threads. Always reuse its own free list.
    const size_t shard_idx = single_publisher_ ? 0 : thread_shard_index();
    {
      std::lock_guard<std::mutex> guard(shards_[shard_idx].mutex);
      if (BlockHeader * hdr = pop_shard_class_locked(shards_[shard_idx], cls)) {
        return hdr;
      }
    }

    if (!reserve_budget(total_bytes)) {
      if (!single_publisher_) {
        if (BlockHeader * stolen = steal_exact(cls, shard_idx)) {
          stolen->shard_idx = static_cast<uint8_t>(shard_idx);
          return stolen;
        }
      }
      evict_at_least(total_bytes, shard_idx);
      if (!reserve_budget(total_bytes)) {
        return nullptr;
      }
    }

    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    auto * hdr = static_cast<BlockHeader *>(
      allocator.allocate(total_bytes, allocator.state));
    if (hdr == nullptr) {
      total_size_.fetch_sub(total_bytes, std::memory_order_relaxed);
      return nullptr;
    }
    hdr->owner = this;
    hdr->next = nullptr;
    hdr->capacity = cap;
    hdr->class_idx = static_cast<uint8_t>(cls);
    hdr->shard_idx = static_cast<uint8_t>(shard_idx);
    return hdr;
  }

  // Return a block that was not wrapped via make_zbytes (BufferPool is still alive).
  void deallocate_untracked(BlockHeader * hdr) noexcept
  {
    push_remote(shards_[hdr->shard_idx], hdr);
  }

  // Return a block wrapped via make_zbytes (lock-free fast path; safe past ~BufferPool).
  void drop_in_flight(BlockHeader * hdr) noexcept
  {
    Shard & shard = shards_[hdr->shard_idx];
    if (shard.alive_atomic.load(std::memory_order_acquire)) {
      push_remote(shard, hdr);
    } else {
      total_size_.fetch_sub(hdr->capacity + sizeof(BlockHeader), std::memory_order_relaxed);
      rcutils_allocator_t allocator = rcutils_get_default_allocator();
      allocator.deallocate(hdr, allocator.state);
    }
    if (shard.in_flight.fetch_sub(1, std::memory_order_acq_rel) == 1) {
      rcutils_allocator_t allocator = rcutils_get_default_allocator();
      drain_all_uncontended(shard, allocator);
      release_impl(1);
    }
  }

  void shutdown_and_release()
  {
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    size_t shards_released = 0;
    for (Shard & shard : shards_) {
      shard.alive_atomic.store(false, std::memory_order_release);
      BlockHeader * local_copy[kPoolNumClasses];
      BlockHeader * remote_copy[kPoolNumClasses];
      {
        std::lock_guard<std::mutex> guard(shard.mutex);
        for (size_t c = 0; c < kPoolNumClasses; ++c) {
          local_copy[c] = shard.local_free[c];
          shard.local_free[c] = nullptr;
          remote_copy[c] = shard.remote_free[c].exchange(nullptr, std::memory_order_acq_rel);
        }
      }
      for (size_t c = 0; c < kPoolNumClasses; ++c) {
        free_list_chain(local_copy[c], allocator);
        free_list_chain(remote_copy[c], allocator);
      }
      if (shard.in_flight.fetch_sub(1, std::memory_order_acq_rel) == 1) {
        // Catch any push_remote() that raced between the drain above and alive_atomic=false.
        drain_all_uncontended(shard, allocator);
        ++shards_released;
      }
    }
    release_impl(1 + shards_released);
  }

  void release_impl(size_t count) noexcept
  {
    if (live_shards_.fetch_sub(count, std::memory_order_acq_rel) == count) {
      delete this;
    }
  }

  const size_t max_size_;
  const bool single_publisher_;
  alignas(64) std::atomic<size_t> total_size_{0};
  alignas(64) std::atomic<size_t> live_shards_{kPoolNumShards + 1};
  std::array<Shard, kPoolNumShards> shards_;
};

void buffer_pool_release_context(void * context)
{
  auto * hdr = static_cast<BufferPool::Impl::BlockHeader *>(context);
  BufferPool::Impl * owner = hdr->owner;
  owner->drop_in_flight(hdr);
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

BufferPool::BufferPool(size_t image_pool_bytes)
: impl_(new Impl(image_pool_bytes, true))
{}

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
  impl_->deallocate_untracked(Impl::header_from_data(buffer.data));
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
  impl_->shards_[hdr->shard_idx].in_flight.fetch_add(1, std::memory_order_relaxed);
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
