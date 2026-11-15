#pragma once

//#include <types.h>


#define CAN_BUS_COUNT      2
#define CAN_NODES_PER_BUS  6   // node_id 0..5
#define MOTORS_COUNT       (CAN_BUS_COUNT * CAN_NODES_PER_BUS)

#define HAL_ERROR_CODES_TO_SAVE_COUNT 3

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  uint32_t last_t;
  uint32_t axis_error;
  uint8_t  axis_state;
} HeartbeatState;

typedef struct
{
  uint32_t last_t;
  float pos;
  float vel;
} EncoderState;

typedef struct
{
  uint32_t last_t;
  float voltage;   // V
  float current;   // A
} BusState;

typedef struct
{
  uint32_t last_t;
  float setpoint;
  float measured;
} IqState;

typedef struct
{
  HeartbeatState  heartbeat;
  EncoderState    encoder;
  BusState        bus;
  IqState         iq;
} MotorState;

typedef struct
{
  uint32_t rx_irq_count;
  uint32_t rx_frame_count;
  uint32_t rx_bad_len_count;
  uint32_t rx_ignored_count;
  uint32_t rx_motor_bad_id;

  uint32_t last_rx_tick;

  uint32_t rx_heartbeats_count;
  uint32_t rx_encoder_estimates_count;
  uint32_t rx_volage_current_count;
  uint32_t rx_iq_count;

  uint32_t it_fifo_full;
  uint32_t it_msg_lost;
  uint32_t it_error_warning;
  uint32_t it_error_passive;
  uint32_t it_bus_off;
  uint32_t it_arb_protocol;
  uint32_t it_data_protocol;

  uint32_t hal_error_code       [HAL_ERROR_CODES_TO_SAVE_COUNT];
  uint32_t hal_error_code_count [HAL_ERROR_CODES_TO_SAVE_COUNT];
} CanStatistics;

extern MotorState motors         [MOTORS_COUNT];
extern MotorState motors_snapshot[MOTORS_COUNT];

// One set per bus (index = MyCan::busIndex(): 0 = FDCAN1, 1 = FDCAN2). They used to be shared, so "when did this bus last receive
// anything" was answered by the other bus as well.
extern CanStatistics can_statistics         [CAN_BUS_COUNT];
extern CanStatistics can_statistics_snapshot[CAN_BUS_COUNT];


static inline int motorSlot( uint8_t bus, uint8_t node_id )
{
  return (bus < CAN_BUS_COUNT && node_id < CAN_NODES_PER_BUS)
       ? bus * CAN_NODES_PER_BUS + node_id : -1;
}


void takeAllMotorsSnapshot();
void takeOneMotorSnapshot( uint8_t motor_id );
// Copies the counters of one bus into can_statistics_snapshot[bus] and restarts them.
// last_rx_tick is a timestamp, not a counter: it is kept.
void takeCanStatisticsSnapshot( uint8_t bus );
void setLastRxTick( uint8_t bus, uint32_t now );


#ifdef __cplusplus
} // extern "C"
#endif
