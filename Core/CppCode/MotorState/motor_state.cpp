#include <cstdint>
#include "motor_state.h"
#include "main.h"
#include <memory.h>


extern "C" {

MotorState motors         [MOTORS_COUNT] = { 0 };
MotorState motors_snapshot[MOTORS_COUNT] = { 0 };

CanStatistics can_statistics          = { 0 };
CanStatistics can_statistics_snapshot = { 0 };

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

void takeCanStatisticsSnapshot()
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  can_statistics_snapshot = can_statistics;
  memset( &can_statistics, 0, sizeof(can_statistics) );

  //__enable_irq();
  __set_PRIMASK( primask );
}

void setLastRxTick( uint32_t now )
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  can_statistics.last_rx_tick = now;

  //__enable_irq();
  __set_PRIMASK( primask );
}


} // extern "C"
