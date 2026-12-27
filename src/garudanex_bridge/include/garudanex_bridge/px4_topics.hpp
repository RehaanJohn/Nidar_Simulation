// Copyright 2026 Prince Patel. BSD-3-Clause.
//
// Resolve topic suffixes from message definitions; PX4 1.14 is unsuffixed.
#pragma once

#include <string>
#include <type_traits>

namespace garudanex::px4
{

// PX4 1.14 messages predate MESSAGE_VERSION and use unsuffixed topics.
template<typename T, typename = void>
struct MessageVersion : std::integral_constant<unsigned, 0> {};

template<typename T>
struct MessageVersion<T, std::void_t<decltype(T::MESSAGE_VERSION)>>
  : std::integral_constant<unsigned, T::MESSAGE_VERSION> {};

template<typename MsgT>
inline std::string topicName(const std::string & base)
{
  constexpr auto version = MessageVersion<MsgT>::value;
  return version == 0 ? base : base + "_v" + std::to_string(version);
}

}  // namespace garudanex::px4
