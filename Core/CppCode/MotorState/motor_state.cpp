#include <cstdint>
#include "motor_state.h"
#include "main.h"
#include <memory.h>


extern "C" {

MotorState motors         [MOTORS_COUNT] = { 0 };
MotorState motors_snapshot[MOTORS_COUNT] = { 0 };

CanStatistics can_statistics         [CAN_BUS_COUNT] = {};
CanStatistics can_statistics_snapshot[CAN_BUS_COUNT] = {};

extern UART_HandleTypeDef huart4;


void takeAllMotorsSnapshot()
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  for ( int i = 0; i < MOTORS_COUNT; ++i )
  {
    motors_snapshot[i] = motors[i];
  }

  //__enable_irq();
  __set_PRIMASK( primask );
}

void takeOneMotorSnapshot( uint8_t motor_id )
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  motors_snapshot[motor_id] = motors[motor_id];

  //__enable_irq();
  __set_PRIMASK( primask );
}

void takeCanStatisticsSnapshot( uint8_t bus )
{
  if ( bus >= CAN_BUS_COUNT )
    return;

  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  can_statistics_snapshot[bus] = can_statistics[bus];

  // The counters restart, the timestamp stays. It used to be zeroed with the rest, and the next health check
  // read "nothing received since boot" and restarted a perfectly healthy bus.
  const uint32_t last_rx_tick = can_statistics[bus].last_rx_tick;
  memset( &can_statistics[bus], 0, sizeof(can_statistics[bus]) );
  can_statistics[bus].last_rx_tick = last_rx_tick;

  //__enable_irq();
  __set_PRIMASK( primask );
}

void setLastRxTick( uint8_t bus, uint32_t now )
{
  if ( bus >= CAN_BUS_COUNT )
    return;

  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  can_statistics[bus].last_rx_tick = now;

  //__enable_irq();
  __set_PRIMASK( primask );
}


} // extern "C"
