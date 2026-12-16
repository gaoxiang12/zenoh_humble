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

#include <array>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>

#include <zenoh.hxx>

#include "rmw/types.h"

#include "attachment_helpers.hpp"
#include "liveliness_utils.hpp"

namespace rmw_zenoh_cpp
{

AttachmentData::AttachmentData(
  const int64_t sequence_number,
  const int64_t source_timestamp,
  const std::array<uint8_t, 16> source_gid)
: sequence_number_(sequence_number),
  source_timestamp_(source_timestamp),
  source_gid_(source_gid)
{
}

AttachmentData::AttachmentData(AttachmentData && data)
{
  sequence_number_ = std::move(data.sequence_number_);
  source_timestamp_ = std::move(data.source_timestamp_);
  source_gid_ = data.source_gid_;
}

///=============================================================================
int64_t AttachmentData::sequence_number() const
{
  return sequence_number_;
}

///=============================================================================
int64_t AttachmentData::source_timestamp() const
{
  return source_timestamp_;
}

///=============================================================================
std::array<uint8_t, 16> AttachmentData::copy_gid() const
{
  return source_gid_;
}

namespace
{
constexpr std::size_t kGidSize = 16;
constexpr std::size_t kAttachmentSize = sizeof(int64_t) + sizeof(int64_t) + 1 + kGidSize;

inline void write_le64(uint8_t * dst, uint64_t val)
{
  dst[0] = static_cast<uint8_t>(val & 0xFFu);
  dst[1] = static_cast<uint8_t>((val >> 8) & 0xFFu);
  dst[2] = static_cast<uint8_t>((val >> 16) & 0xFFu);
  dst[3] = static_cast<uint8_t>((val >> 24) & 0xFFu);
  dst[4] = static_cast<uint8_t>((val >> 32) & 0xFFu);
  dst[5] = static_cast<uint8_t>((val >> 40) & 0xFFu);
  dst[6] = static_cast<uint8_t>((val >> 48) & 0xFFu);
  dst[7] = static_cast<uint8_t>((val >> 56) & 0xFFu);
}

inline uint64_t read_le64(const uint8_t * src)
{
  return static_cast<uint64_t>(src[0]) |
         (static_cast<uint64_t>(src[1]) << 8) |
         (static_cast<uint64_t>(src[2]) << 16) |
         (static_cast<uint64_t>(src[3]) << 24) |
         (static_cast<uint64_t>(src[4]) << 32) |
         (static_cast<uint64_t>(src[5]) << 40) |
         (static_cast<uint64_t>(src[6]) << 48) |
         (static_cast<uint64_t>(src[7]) << 56);
}
}  // namespace

zenoh::Bytes AttachmentData::serialize_to_zbytes()
{
  uint8_t buf[kAttachmentSize];
  write_le64(buf, static_cast<uint64_t>(this->sequence_number_));
  write_le64(buf + 8, static_cast<uint64_t>(this->source_timestamp_));
  buf[16] = static_cast<uint8_t>(kGidSize);
  std::memcpy(buf + 17, this->source_gid_.data(), kGidSize);

  zenoh::Bytes bytes;
  ::z_bytes_copy_from_buf(zenoh::interop::as_owned_c_ptr(bytes), buf, kAttachmentSize);
  return bytes;
}

AttachmentData::AttachmentData(const zenoh::Bytes & bytes)
{
  uint8_t tmp[kAttachmentSize];
  const uint8_t * ptr = nullptr;
#if defined(Z_FEATURE_UNSTABLE_API)
  auto view = bytes.get_contiguous_view();
  if (view.has_value() && view->len >= kAttachmentSize) {
    ptr = view->data;
  }
#endif
  if (ptr == nullptr) {
    auto reader = bytes.reader();
    if (reader.read(tmp, kAttachmentSize) != kAttachmentSize) {
      throw std::runtime_error("Invalid attachment size");
    }
    ptr = tmp;
  }
  if (ptr[16] != kGidSize) {
    throw std::runtime_error("Invalid attachment GID length");
  }
  this->sequence_number_ = static_cast<int64_t>(read_le64(ptr));
  this->source_timestamp_ = static_cast<int64_t>(read_le64(ptr + 8));
  std::memcpy(this->source_gid_.data(), ptr + 17, kGidSize);
}
}  // namespace rmw_zenoh_cpp
