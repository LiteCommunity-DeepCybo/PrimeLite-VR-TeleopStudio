// Locks in the SafetyStatus.flags bit positions. If a bit moves accidentally
// (e.g. someone renumbers in the .msg or inserts a flag in the middle), this
// test fails — prevents silent ABI breakage for downstream consumers that
// read /safety_status off the wire.

#include <gtest/gtest.h>

#include <cstdint>
#include <set>

#include "bar_msgs/msg/safety_status.hpp"

namespace
{
using Msg = bar_msgs::msg::SafetyStatus;
}  // namespace

TEST(SafetyStatusFlags, BitValuesArePinned)
{
  // Each constant must equal exactly 1 << N for its documented N. Spelled
  // out so the diff on any renumbering is obvious in code review.
  EXPECT_EQ(Msg::FLAG_BUS_OFF, 1u << 0);
  EXPECT_EQ(Msg::FLAG_RX_TIMEOUT, 1u << 1);
  EXPECT_EQ(Msg::FLAG_TX_QUEUE_OVERRUN, 1u << 2);
  EXPECT_EQ(Msg::FLAG_MOTOR_FAULT, 1u << 3);
  EXPECT_EQ(Msg::FLAG_TEMPERATURE_LIMIT, 1u << 4);
  EXPECT_EQ(Msg::FLAG_INVALID_FRAME, 1u << 5);
}

TEST(SafetyStatusFlags, AllFlagsAreUniqueSingleBitValues)
{
  const std::uint32_t flags[] = {
    Msg::FLAG_BUS_OFF,
    Msg::FLAG_RX_TIMEOUT,
    Msg::FLAG_TX_QUEUE_OVERRUN,
    Msg::FLAG_MOTOR_FAULT,
    Msg::FLAG_TEMPERATURE_LIMIT,
    Msg::FLAG_INVALID_FRAME,
  };

  std::set<std::uint32_t> seen;
  for (auto f : flags) {
    EXPECT_NE(f, 0u) << "flag is zero — not a real bit position";
    EXPECT_EQ(f & (f - 1), 0u) << "flag 0x" << std::hex << f << " is not a single bit";
    EXPECT_TRUE(seen.insert(f).second) << "duplicate flag value 0x" << std::hex << f;
  }
}

TEST(SafetyStatusFlags, LevelEnumIsPinned)
{
  // Same uniqueness story for the level enum — mode_manager's on_safety()
  // depends on these values.
  EXPECT_EQ(Msg::OK, 0u);
  EXPECT_EQ(Msg::WARNING, 1u);
  EXPECT_EQ(Msg::FAULT, 2u);
  EXPECT_EQ(Msg::CRITICAL, 3u);
}
