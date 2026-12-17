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

#include "attachment_helpers.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <stdexcept>

#include <zenoh.hxx>

namespace rmw_zenoh_cpp
{
namespace
{
inline void write_le64(uint8_t * dst, uint64_t val) noexcept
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

inline uint64_t read_le64(const uint8_t * src) noexcept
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

zenoh::Bytes AttachmentData::serialize_from_template(
  const SerializedTemplate & tmpl,
  int64_t sequence_number,
  int64_t source_timestamp) noexcept
{
  uint8_t buf[kSerializedSize];
  write_le64(buf, static_cast<uint64_t>(sequence_number));
  write_le64(buf + 8, static_cast<uint64_t>(source_timestamp));
  std::memcpy(buf + 16, tmpl.data() + 16, 1 + kGidSize);

  zenoh::Bytes bytes;
  ::z_bytes_copy_from_buf(zenoh::interop::as_owned_c_ptr(bytes), buf, kSerializedSize);
  return bytes;
}

zenoh::Bytes AttachmentData::serialize_to_zbytes() const noexcept
{
  uint8_t buf[kSerializedSize];
  write_le64(buf, static_cast<uint64_t>(this->sequence_number_));
  write_le64(buf + 8, static_cast<uint64_t>(this->source_timestamp_));
  buf[16] = static_cast<uint8_t>(kGidSize);
  std::memcpy(buf + 17, this->source_gid_.data(), kGidSize);

  zenoh::Bytes bytes;
  ::z_bytes_copy_from_buf(zenoh::interop::as_owned_c_ptr(bytes), buf, kSerializedSize);
  return bytes;
}

bool AttachmentData::try_parse(const zenoh::Bytes & bytes, AttachmentData & out) noexcept
{
  uint8_t tmp[kSerializedSize];
  const uint8_t * ptr = nullptr;
#if defined(Z_FEATURE_UNSTABLE_API)
  ::z_view_slice_t view;
  if (::z_bytes_get_contiguous_view(zenoh::interop::as_loaned_c_ptr(bytes), &view) == Z_OK) {
    if (::z_slice_len(::z_loan(view)) >= kSerializedSize) {
      ptr = ::z_slice_data(::z_loan(view));
    }
  }
#endif
  if (ptr == nullptr) {
    ::z_bytes_reader_t reader = ::z_bytes_get_reader(zenoh::interop::as_loaned_c_ptr(bytes));
    if (::z_bytes_reader_read(&reader, tmp, kSerializedSize) != kSerializedSize) {
      return false;
    }
    ptr = tmp;
  }
  if (ptr[16] != kGidSize) {
    return false;
  }
  out.sequence_number_ = static_cast<int64_t>(read_le64(ptr));
  out.source_timestamp_ = static_cast<int64_t>(read_le64(ptr + 8));
  std::memcpy(out.source_gid_.data(), ptr + 17, kGidSize);
  return true;
}

AttachmentData::AttachmentData(const zenoh::Bytes & bytes)
{
  if (!try_parse(bytes, *this)) {
    throw std::runtime_error("Invalid attachment data");
  }
}
}  // namespace rmw_zenoh_cpp
