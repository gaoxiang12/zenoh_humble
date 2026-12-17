// Copyright 2026 The rmw_zenoh Contributors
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

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <thread>
#include <utility>

#include "rcutils/env.h"
#include "zenoh_config.hpp"
#include "zenoh_utils.hpp"

namespace
{
using rmw_zenoh_cpp::BufferPool;
using rmw_zenoh_cpp::ImageShmPool;
constexpr size_t kFrame = 60000;
constexpr size_t kBudget = 65536;

TEST(ImagePool, parses_budget_in_bytes)
{
  constexpr char name[] = "RMW_ZENOH_IMAGE_POOL_SIZE_BYTES";
  const char * original = nullptr;
  ASSERT_EQ(nullptr, rcutils_get_env(name, &original));
  const std::string saved(original);
  for (const char * invalid : {"", "0", "-1", "8MiB", "18446744073709551616"}) {
    EXPECT_TRUE(rcutils_set_env(name, invalid));
    EXPECT_EQ(0u, rmw_zenoh_cpp::zenoh_image_pool_size());
  }
  EXPECT_TRUE(rcutils_set_env(name, "25165824"));
  EXPECT_EQ(25165824u, rmw_zenoh_cpp::zenoh_image_pool_size());
  EXPECT_TRUE(rcutils_set_env(name, saved.c_str()));
}

TEST(ImagePool, heap_budget_is_private_and_reusable_across_threads)
{
  BufferPool first(kBudget);
  BufferPool second(kBudget);
  auto frame = first.allocate(kFrame);
  ASSERT_TRUE(frame);
  frame->data[0] = 42;
  auto held = first.make_zbytes(*frame, kFrame);
  EXPECT_FALSE(first.allocate(kFrame));
  auto other = second.allocate(kFrame);
  ASSERT_TRUE(other);
  second.deallocate(*other);
  std::thread consumer([payload = std::move(held)]() {EXPECT_EQ(payload.size(), kFrame);});
  consumer.join();
  auto reused = first.allocate(kFrame);
  ASSERT_TRUE(reused);
  EXPECT_EQ(reused->data, frame->data);
  first.deallocate(*reused);
  EXPECT_FALSE(first.allocate(kBudget + 1));
  auto smaller = first.allocate(kFrame / 2);
  ASSERT_TRUE(smaller);
  first.deallocate(*smaller);
}

TEST(ImagePool, queued_frame_outlives_publisher)
{
  zenoh::Bytes held;
  {
    BufferPool pool(kBudget);
    auto frame = pool.allocate(kFrame);
    ASSERT_TRUE(frame);
    frame->data[0] = 42;
    held = pool.make_zbytes(*frame, 1);
  }
  ASSERT_EQ(held.size(), 1u);
  EXPECT_EQ(held.as_vector().front(), 42);
}

TEST(ImagePool, shared_memory_exhaustion_is_local_to_one_publisher)
{
  ImageShmPool first(kBudget);
  ImageShmPool second(kBudget, true);
  EXPECT_FALSE(first.allocate(0));
  EXPECT_FALSE(first.allocate(kBudget + 1));
  auto frame = first.allocate(kFrame);
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->len(), kFrame);
  EXPECT_FALSE(first.allocate(kFrame));
  auto other = second.allocate(kFrame);
  ASSERT_TRUE(other);
  frame.reset();
  EXPECT_TRUE(first.allocate(kFrame));
}

TEST(ImagePool, shared_frame_outlives_its_provider)
{
  zenoh::Bytes held;
  {
    ImageShmPool pool(kBudget);
    auto frame = pool.allocate(kFrame);
    ASSERT_TRUE(frame);
    frame->data()[0] = 12;
    frame->data()[kFrame - 1] = 34;
    held = zenoh::Bytes(std::move(*frame));
  }
  const auto copy = held.as_vector();
  ASSERT_EQ(copy.size(), kFrame);
  EXPECT_EQ(copy.front(), 12);
  EXPECT_EQ(copy.back(), 34);
}
}  // namespace
