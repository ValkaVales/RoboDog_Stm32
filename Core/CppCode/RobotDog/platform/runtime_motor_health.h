#pragma once

#include "Motor/ODrive/motor_state.h"
#include <cmath>

// Kept independent of HAL so the fault policy can be exercised with recorded/synthetic snapshots.
inline bool motorRuntimeHealthy( MotorState const& m, uint32_t now,
                                 uint32_t encoder_max_age_ms, uint32_t heartbeat_max_age_ms,
                                 uint8_t closed_loop_state )
{
  return m.encoder.last_t       != 0 && now - m.encoder  .last_t <= encoder_max_age_ms
      && m.heartbeat.last_t     != 0 && now - m.heartbeat.last_t <= heartbeat_max_age_ms
      && m.heartbeat.axis_error == 0 && m.heartbeat.axis_state == closed_loop_state
      && std::isfinite( m.encoder.pos ) && std::isfinite( m.encoder.vel );
}
