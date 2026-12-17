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

#ifndef DETAIL__ATTACHMENT_HELPERS_HPP_
#define DETAIL__ATTACHMENT_HELPERS_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include <zenoh.hxx>

#include "rmw/types.h"

namespace rmw_zenoh_cpp
{
///=============================================================================
class AttachmentData final
{
public:
  static constexpr std::size_t kGidSize = 16;
  static constexpr std::size_t kSerializedSize =
    sizeof(int64_t) + sizeof(int64_t) + 1 + kGidSize;
  using SerializedTemplate = std::array<uint8_t, kSerializedSize>;

  AttachmentData() noexcept = default;

  AttachmentData(
    const int64_t sequence_number,
    const int64_t source_timestamp,
    const std::array<uint8_t, kGidSize> & source_gid) noexcept
  : sequence_number_(sequence_number),
    source_timestamp_(source_timestamp),
    source_gid_(source_gid)
  {
  }

  explicit AttachmentData(const zenoh::Bytes & bytes);
  AttachmentData(AttachmentData && data) noexcept = default;
  AttachmentData & operator=(AttachmentData && data) noexcept = default;
  AttachmentData(const AttachmentData & data) noexcept = default;
  AttachmentData & operator=(const AttachmentData & data) noexcept = default;

  /// Non-throwing parser suitable for calling inside C/Rust FFI callbacks.
  static bool try_parse(const zenoh::Bytes & bytes, AttachmentData & out) noexcept;

  /// Pre-populate the invariant GID suffix of a 33-byte attachment template.
  static SerializedTemplate make_template(const std::array<uint8_t, kGidSize> & gid) noexcept
  {
    SerializedTemplate tmpl{};
    tmpl[16] = static_cast<uint8_t>(kGidSize);
    std::memcpy(tmpl.data() + 17, gid.data(), kGidSize);
    return tmpl;
  }

  /// Serialize using a pre-populated template (thread-safe: copies template onto stack).
  static zenoh::Bytes serialize_from_template(
    const SerializedTemplate & tmpl,
    int64_t sequence_number,
    int64_t source_timestamp) noexcept;

  int64_t sequence_number() const noexcept {return sequence_number_;}
  int64_t source_timestamp() const noexcept {return source_timestamp_;}
  const std::array<uint8_t, kGidSize> & gid() const noexcept {return source_gid_;}
  std::array<uint8_t, kGidSize> copy_gid() const noexcept {return source_gid_;}

  zenoh::Bytes serialize_to_zbytes() const noexcept;

private:
  int64_t sequence_number_{0};
  int64_t source_timestamp_{0};
  std::array<uint8_t, kGidSize> source_gid_{};
};
}  // namespace rmw_zenoh_cpp

#endif  // DETAIL__ATTACHMENT_HELPERS_HPP_
