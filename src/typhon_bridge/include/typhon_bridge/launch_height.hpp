#pragma once

#include <cmath>
#include <cstdint>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

namespace typhon
{
// Local NED zero can be set while the model is still settling. Track the
// stationary pad in standby, then freeze it for the duration of the flight.
class LaunchHeight
{
public:
  using Status = px4_msgs::msg::VehicleStatus;
  using Position = px4_msgs::msg::VehicleLocalPosition;

  void status(const Status & msg)
  {
    standby_ = msg.arming_state == Status::ARMING_STATE_STANDBY;
    status_time_ = msg.timestamp;
  }

  bool update(const Position & msg)
  {
    if (!msg.z_valid || !std::isfinite(msg.z)) {
      return false;
    }
    if (standby_ && msg.timestamp >= status_time_ && msg.timestamp - status_time_ < 1000000 &&
        std::isfinite(msg.vz) && std::abs(msg.vz) < 0.1F) {
      pad_z_ = msg.z;
      ready_ = true;
    } else if (ready_ && msg.z_reset_counter != reset_) {
      // PX4 only reports the most recent reset delta.
      if (static_cast<uint8_t>(msg.z_reset_counter - reset_) != 1 ||
          !std::isfinite(msg.delta_z)) {
        ready_ = false;
      } else {
        pad_z_ += msg.delta_z;
      }
    }
    reset_ = msg.z_reset_counter;
    return ready_;
  }

  double down(double local_z) const { return local_z - pad_z_; }

private:
  bool standby_{false}, ready_{false};
  uint64_t status_time_{0};
  uint8_t reset_{0};
  double pad_z_{0};
};
}  // namespace typhon
