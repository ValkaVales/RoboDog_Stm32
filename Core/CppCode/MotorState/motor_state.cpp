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


void unitTests01()
{
  uint8_t data[4];
  data[0] = 17;
  data[1] = 35;
  data[2] = 142;
  data[3] = 13;

  uint32_t d1 = (uint32_t)data[0] | ((uint32_t)data[1]<<8) | ((uint32_t)data[2]<<16) | ((uint32_t)data[3]<<24);
  uint32_t d2 = *(uint32_t*)(&data[0]);

  if ( d1 == d2 )
    HAL_UART_Transmit( &huart4, (const uint8_t *)"111\r\n", 5, 1000 );
  else
    HAL_UART_Transmit( &huart4, (const uint8_t *)"555\r\n", 5, 1000 );

  // check float
  float pos1 = *(float*)(&data[0]);;
  float pos2;
  memcpy( &pos2, &data[0], 4 );

  if ( pos1 == pos2 )
    HAL_UART_Transmit( &huart4, (const uint8_t *)"222\r\n", 5, 1000 );
  else
    HAL_UART_Transmit( &huart4, (const uint8_t *)"888\r\n", 5, 1000 );
}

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
