#include "telemetry.h"
#include "Dbg/dbg.h"
#include "zygo/math/common/scalar.h"
#include <cmath>


extern "C" volatile uint32_t rx_frames_by_bus[2];

static const char* const LEG_NAMES[LEGS_COUNT] = { "FL", "FR", "RL", "RR" };

// An overrun is a tick longer than this (the loop clamps dt here as well).
static const u32 OVERRUN_US = APP_LOOP_MAX_DT_US;


Telemetry::Telemetry( RobotDog& robot, MyCan& can_front, MyCan& can_rear, BatteryGuard const& battery, MotorLoadGuard const& motor_load )
  : robot      ( robot )
  , can_front  ( can_front )
  , can_rear   ( can_rear )
  , battery    ( battery )
  , motor_load ( motor_load )
{
  listRobotMotors( robot, motors );
}

void Telemetry::begin()
{
  // Zero means disabled or BLOCKING logs: never run high-rate diagnostics then.
  const u32 baud = dbgDmaBaudRate();

  // Budget ~1536 bytes per sample plus ordinary logs; leave UART headroom.
  trace_period_ms = baud >= 921600 ? 20
                  : baud >= 460800 ? 40
                  : baud >= 230400 ? 80
                  : baud >= 115200 ? 160 : 0;

#if !APP_LOG_TRACE && !APP_LOG_IQ_PEAKS
  trace_period_ms = 0; // nothing needs the samples
#endif

  const u32 now = HAL_GetTick();
  last_trace_ms      = now;
  last_peaks_log_ms  = now;
  last_health_ms     = now;
  last_bus_log_ms    = now;
  last_vbus_ms       = now;
  last_load_log_ms   = now;

#if APP_LOG_TRACE
  logg( "TRACE,v1,baud=%lu,period_ms=%lu,mode=%d,rows_every=%d", (unsigned long)baud, (unsigned long)trace_period_ms, (int)robot.movingMode(), (int)APP_LOG_TRACE_EVERY );
  logg( "# T,seq,t_ms,motor,target_deg,actual_deg,vel_deg_s,iq_set_A,iq_A,enc_age_ms,iq_age_ms,new_mask,state,axis_error_hex,hb_age_ms" );
  logg( "# Angles: actuator OUTPUT coordinates; knee=a2=q1+q2, NOT relative knee q2. Iq: native motor sign." );
  logg( "# Hip and knee angles are those of the DRIVES: with the wind-up compensation on, target and actual both lead the link by torque_ff / stiffness." );
  logg( "# new_mask: bit0=encoder changed, bit1=Iq changed; age=-1 means never received; target=nan means no target." );
#endif
  logg( "# H,t_ms,mode,loop_max_us,overruns (last interval). seq increments per snapshot; gaps indicate lost log rows." );
#if APP_LOG_BATTERY
  logg( "# V,t_ms,front_bus_V,rear_bus_V: bus voltage measured by the FL hip / RL hip drive; nan = no answer within the last second." );
#endif
#if APP_LOG_MOTOR_LOAD
  logg( "# L,t_ms,FL_A,FL_H,FL_K,FR_A,FR_H,FR_K,RL_A,RL_H,RL_K,RR_A,RR_H,RR_K: RMS torque over the last ~%.0f s, %% of the continuous torque.", (double)APP_MOTOR_LOAD_WINDOW_S );
#endif

  if ( trace_period_ms == 0 )
    logg( "TRACE disabled: need DMA UART logging at >=115200 baud. Recommended 921600 baud for 50 Hz snapshots." );
  else if ( trace_period_ms > 20 )
    logg( "TRACE reduced rate: set logging UART AND terminal to 921600 baud for 50 Hz snapshots." );
}

void Telemetry::onTick( u32 raw_loop_us )
{
  updMax( loop_max_us, raw_loop_us );
  if ( raw_loop_us > OVERRUN_US )
    ++loop_overruns;

  const u32 now_ms = HAL_GetTick();

  if ( trace_period_ms != 0 && now_ms - last_trace_ms >= trace_period_ms )
  {
    last_trace_ms = now_ms;
    sampleAllMotors();
  }

  if ( now_ms - last_health_ms >= 1000 )
  {
    last_health_ms = now_ms;
    logg( "H,%lu,%d,%lu,%lu", (unsigned long)now_ms, (int)robot.movingMode(), (unsigned long)loop_max_us, (unsigned long)loop_overruns );
    loop_max_us   = 0;
    loop_overruns = 0;
  }

#if APP_LOG_IQ_PEAKS
  if ( now_ms - last_peaks_log_ms >= 1000 )
  {
    last_peaks_log_ms = now_ms;
    logIqPeaks();
  }
#endif

#if APP_LOG_BUS_ERRORS
  if ( now_ms - last_bus_log_ms >= 3000 )
  {
    last_bus_log_ms = now_ms;
    logBusErrors();
  }
#endif

#if APP_LOG_BATTERY
  // What the BatteryGuard has read (it asks 4 times a second; the levels and what they do are its business).
  if ( now_ms - last_vbus_ms >= 1000 )
  {
    last_vbus_ms = now_ms;
    logg( "V,%lu,%.2f,%.2f", (unsigned long)now_ms, (double)battery.busVoltage( 0 ), (double)battery.busVoltage( 1 ) );
  }
#endif

#if APP_LOG_MOTOR_LOAD
  if ( now_ms - last_load_log_ms >= 5000 )
  {
    last_load_log_ms = now_ms;
    logMotorLoad( now_ms );
  }
#endif
}

void Telemetry::logMotorLoad( u32 now_ms )
{
  int pct[MOTORS_COUNT];
  for ( int i = 0; i < MOTORS_COUNT; ++i )
    pct[i] = (int)( motor_load.load( i ) * 100.0f + 0.5f );

  logg( "L,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d", (unsigned long)now_ms,
        pct[0], pct[1], pct[2], pct[3], pct[4], pct[5], pct[6], pct[7], pct[8], pct[9], pct[10], pct[11] );
}

void Telemetry::sampleAllMotors()
{
  takeAllMotorsSnapshot();

  const u32 sample_ms = HAL_GetTick();
  ++trace_seq;

  for ( int i = 0; i < MOTORS_COUNT; ++i )
  {
    unsigned slot;
    if ( !motors[i].slot( slot ) )
      continue; // a leg without hardware: there is no such entry in motors_snapshot (the index used to run past the array)

    ODriveAxis& motor = *motors[i].drive;
    const MotorState& state = motors_snapshot[slot];

    const u32 enc_t = state.encoder.last_t;
    const u32 iq_t  = state.iq.last_t;

    const unsigned fresh = (enc_t != 0 && enc_t != previous_enc_t[i] ? 1u : 0u)
                         | (iq_t  != 0 && iq_t  != previous_iq_t [i] ? 2u : 0u);

    previous_enc_t[i] = enc_t;
    previous_iq_t [i] = iq_t;

#if APP_LOG_IQ_PEAKS
    const auto& iq   = state.iq;
    IqPeak&     peak = iq_peaks[i];

    if ( fresh == 0b11 && std::isfinite( iq.measured ) && std::isfinite( iq.setpoint ) )
    {
      if ( peak.samples == 0 || std::fabs( iq.measured ) > std::fabs( peak.measured ) )
      {
        peak.measured = iq.measured;
        peak.setpoint = iq.setpoint;
      }

      ++peak.samples;
    }
#endif

#if APP_LOG_TRACE
    // These getters read the SAME snapshot; never request a new one here.
    if ( trace_seq % APP_LOG_TRACE_EVERY == 0 )
    logg( "T,%lu,%lu,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%ld,%ld,%u,%u,%lX,%ld",
        (unsigned long)trace_seq,
        (unsigned long)sample_ms,
        motors[i].name,
        motor.hasTargetAngle() ? motor.targetAngleDeg() : NAN,
        enc_t ? motor.curPosDeg( false ) : NAN,
        enc_t ? motor.curVelocityDegPerSec( false ) : NAN,
        iq_t ? state.iq.setpoint : NAN,
        iq_t ? state.iq.measured : NAN,
        enc_t ? (long)(u32)(sample_ms - enc_t) : -1L,
        iq_t  ? (long)(u32)(sample_ms - iq_t ) : -1L,
        fresh,
        (unsigned)state.heartbeat.axis_state,
        (unsigned long)state.heartbeat.axis_error,
        state.heartbeat.last_t ? (long)(u32)(sample_ms - state.heartbeat.last_t) : -1L
      );
#endif
  }
}

void Telemetry::logIqPeaks()
{
  logg( "---------- Iq PEAKS ----------" );

  for ( int leg = 0; leg < LEGS_COUNT; ++leg )
  {
    IqPeak const& abduction = iq_peaks[leg * 3];
    IqPeak const& hip       = iq_peaks[leg * 3 + 1];
    IqPeak const& knee      = iq_peaks[leg * 3 + 2];

    logg( "%s: ABD %+.2f (set %+.2f)  HIP %+.2f (set %+.2f)  KNEE %+.2f (set %+.2f)  n=%lu/%lu/%lu",
        LEG_NAMES[leg],
        abduction.measured, abduction.setpoint,
        hip.measured, hip.setpoint,
        knee.measured, knee.setpoint,
        (unsigned long)abduction.samples,
        (unsigned long)hip.samples,
        (unsigned long)knee.samples
    );
  }

  for ( IqPeak& peak : iq_peaks )
    peak = IqPeak();
}

// Reading ECR resets CEL, so 'errors' = protocol errors since the previous call.
static void logOneBus( MyCan& can )
{
  FDCAN_GlobalTypeDef* f = can.getHandle()->Instance;
  const int bus = (f == FDCAN1) ? 0 : 1;
  const u32 ecr = f->ECR;
  const u32 psr = f->PSR;

  logg( "FDCAN%d  frames %lu  errors %lu  TEC %lu  REC %lu  LEC %lu  EP %lu",
        bus + 1, rx_frames_by_bus[bus],
        (ecr >> 16) & 0xFFu, ecr & 0xFFu, (ecr >> 8) & 0x7Fu, psr & 7u, (psr >> 5) & 1u );
}

// Only when something has changed since the last report: the row does not exist on a healthy bus.
void Telemetry::logTxProblems( MyCan& can )
{
  const unsigned bus = can.busIndex();
  if ( bus >= CAN_BUS_COUNT )
    return;

  const u32 dropped  = can.txDroppedTotal();
  const u32 bus_offs = can.busOffRecoveries();

  if ( dropped == reported_tx_dropped[bus] && bus_offs == reported_bus_offs[bus] )
    return;

  logg( "FDCAN%u  TX: %lu frame(s) not queued (TX FIFO full / HAL error) since the last report, %lu in total;  bus-off recoveries %lu",
        bus + 1, (unsigned long)( dropped - reported_tx_dropped[bus] ), (unsigned long)dropped, (unsigned long)bus_offs );

  reported_tx_dropped[bus] = dropped;
  reported_bus_offs  [bus] = bus_offs;
}

void Telemetry::logBusErrors()
{
  logOneBus( can_front );
  logOneBus( can_rear );

  logTxProblems( can_front );
  logTxProblems( can_rear );
}
