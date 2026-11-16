#include "motor_load_guard.h"
#include "../app_config.h"
#include "Dbg/dbg.h"
#include <cmath>


MotorLoadGuard::MotorLoadGuard( RobotDog& robot )
  : robot ( robot )
{
  listRobotMotors( robot, motors );

  for ( int i = 0; i < MOTORS_COUNT; ++i )
  {
    mean_sq_torque[i] = 0.0f;
    last_iq_t[i]      = 0;
  }
}

void MotorLoadGuard::begin()
{
  const u32 now = HAL_GetTick();
  last_iq_request_ms = now;
  last_sample_ms     = now;

  logg( "MotorLoadGuard: window %.0f s, warning at %.0f %% of the continuous torque, lie down at %.0f %% (0 = off)",
        (double)APP_MOTOR_LOAD_WINDOW_S, (double)( APP_MOTOR_LOAD_WARN * 100.0f ), (double)( APP_MOTOR_LOAD_LIE_DOWN * 100.0f ) );
}

// One read-only request per tick, alternating the CAN buses, no waiting, no catch-up.
// At the nominal 2 ms tick every motor is polled every 24 ms (~42 Hz).
void MotorLoadGuard::requestNextIq( u32 now_ms )
{
  if ( now_ms - last_iq_request_ms < IQ_REQUEST_PERIOD_MS )
    return;

  last_iq_request_ms = now_ms;

  const u32 motor_index = (iq_cursor % 2) * 6 + iq_cursor / 2;
  iq_cursor = (iq_cursor + 1) % MOTORS_COUNT;

  unsigned slot;
  if ( motors[motor_index].slot( slot ) ) // a leg without hardware has nobody to ask
    motors[motor_index].drive->requestIq();
}

void MotorLoadGuard::countNewSamples()
{
  takeAllMotorsSnapshot();

  for ( int i = 0; i < MOTORS_COUNT; ++i )
  {
    unsigned slot;
    if ( !motors[i].slot( slot ) )
      continue;

    const auto& iq = motors_snapshot[slot].iq;

    if ( iq.last_t == 0 || iq.last_t == last_iq_t[i] )
      continue; // nothing new

    // The time this sample stands for: since the previous one. The very first has no "since" - it only starts the clock.
    u32 gap_ms = last_iq_t[i] ? iq.last_t - last_iq_t[i] : 0;
    last_iq_t[i] = iq.last_t;

    if ( gap_ms == 0 || !std::isfinite( iq.measured ) )
      continue;

    if ( gap_ms > MAX_SAMPLE_GAP_MS )
      gap_ms = MAX_SAMPLE_GAP_MS;

    const float torque = std::fabs( iq.measured ) * motors[i].kt_nm_per_a;

    float share = ( gap_ms * 0.001f ) / APP_MOTOR_LOAD_WINDOW_S;
    if ( share > 1.0f )
      share = 1.0f;

    mean_sq_torque[i] += ( torque * torque - mean_sq_torque[i] ) * share;
  }
}

float MotorLoadGuard::rmsTorqueNm( int motor ) const
{
  return std::sqrt( mean_sq_torque[motor] );
}

float MotorLoadGuard::load( int motor ) const
{
  const float cont = motors[motor].cont_torque_nm;
  return cont > 0.0f ? rmsTorqueNm( motor ) / cont : 0.0f;
}

int MotorLoadGuard::mostLoaded() const
{
  int worst = 0;
  for ( int i = 1; i < MOTORS_COUNT; ++i )
    if ( load( i ) > load( worst ) )
      worst = i;

  return worst;
}

void MotorLoadGuard::update( u32 now_ms )
{
  requestNextIq( now_ms );

  if ( now_ms - last_sample_ms < SAMPLE_PERIOD_MS )
    return;

  last_sample_ms = now_ms;

  countNewSamples();

  const int   worst      = mostLoaded();
  const float worst_load = load( worst );

  const float warn_load = APP_MOTOR_LOAD_WARN;
  if ( warn_load > 0.0f )
  {
    if ( worst_load >= warn_load )
    {
      if ( !warning_active || now_ms - last_warn_ms >= WARN_REPEAT_MS )
      {
        warning_active = true;
        last_warn_ms   = now_ms;

        logErr( "Motor load: %s at %.0f %% - %.1f N*m RMS, its continuous torque is %.1f N*m",
                motors[worst].name, (double)( worst_load * 100.0f ), (double)rmsTorqueNm( worst ), (double)motors[worst].cont_torque_nm );
      }
    }
    else if ( warning_active && worst_load < 0.9f * warn_load ) // 10 % of hysteresis: no chatter around the level
    {
      warning_active = false;
      logg( "Motor load: back to normal, the highest is %s at %.0f %%", motors[worst].name, (double)( worst_load * 100.0f ) );
    }
  }

  const float lie_down_load = APP_MOTOR_LOAD_LIE_DOWN;
  if ( lie_down_load > 0.0f && worst_load >= lie_down_load && !robot.isStopped() )
  {
    logErr( "Motor load: %s at %.0f %% (limit %.0f %%) - lying down to let it cool",
            motors[worst].name, (double)( worst_load * 100.0f ), (double)( lie_down_load * 100.0f ) );
    robot.requestLieDown( "motor load" );
  }
}
