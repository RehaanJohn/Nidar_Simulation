#include <gtest/gtest.h>
#include "typhon_bridge/launch_height.hpp"

using typhon::LaunchHeight;

TEST(LaunchHeight, RejectAirborneStartupAndTrackPad)
{
  LaunchHeight ref;
  LaunchHeight::Position p;
  LaunchHeight::Status s;
  p.z_valid = true;
  p.z = -0.944F;
  s.arming_state = LaunchHeight::Status::ARMING_STATE_ARMED;
  ref.status(s);
  EXPECT_FALSE(ref.update(p));
  s.arming_state = LaunchHeight::Status::ARMING_STATE_STANDBY;
  ref.status(s);
  EXPECT_TRUE(ref.update(p));
  EXPECT_DOUBLE_EQ(ref.down(p.z), 0.0);
  s.arming_state = LaunchHeight::Status::ARMING_STATE_ARMED;
  ref.status(s);
  p.z -= 1.5F;
  ASSERT_TRUE(ref.update(p));
  EXPECT_NEAR(ref.down(p.z), -1.5, 1e-5);
  p.delta_z = 0.3F;
  p.z += p.delta_z;
  ++p.z_reset_counter;
  ASSERT_TRUE(ref.update(p));
  EXPECT_NEAR(ref.down(p.z), -1.5, 1e-5);
  p.z_reset_counter += 2;
  EXPECT_FALSE(ref.update(p));
}
