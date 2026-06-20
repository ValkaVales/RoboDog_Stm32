#pragma once

//#include <types.h>


#define MOTORS_COUNT 3

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  uint32_t last_t;
  uint32_t axis_error;
  uint8_t  axis_state;
  //uint8_t procedure_result;
  //bool trajectory_done;
  //uint8_t is_valid;
} HeartbeatState;

typedef struct
{
  uint32_t last_t;
  float pos;
  float vel;
  //uint8_t is_valid;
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

extern MotorState motors         [MOTORS_COUNT];
extern MotorState motors_snapshot[MOTORS_COUNT];


void unitTests01();
void takeMotorsSnapshot();
void takeOneMotorSnapshot( uint8_t motor_id );


#ifdef __cplusplus
} // extern "C"
#endif
