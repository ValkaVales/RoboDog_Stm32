#include "telemetry.h"
#include "Dbg/dbg.h"
#include "zygo/math/common/scalar.h"
#include <cmath>


extern "C" volatile uint32_t rx_frames_by_bus[2];

static const char* const MOTOR_NAMES[MOTORS_COUNT] = {
  "FL_A", "FL_H", "FL_K", "FR_A", "FR_H", "FR_K",
  "RL_A", "RL_H", "RL_K", "RR_A", "RR_H", "RR_K"
};

static const char* const LEG_NAMES[LEGS_COUNT] = { "FL", "FR", "RL", "RR" };

// An overrun is a tick longer than this (the loop clamps dt here as well).
static const u32 OVERRUN_US = APP_LOOP_MAX_DT_US;


Telemetry::Telemetry( RobotDog& robot, MyCan& can_front, MyCan& can_rear )
  : robot     ( robot )
  , can_front ( can_front )
  , can_rear  ( can_rear )
{
  RobotDog_Leg* const legs[LEGS_COUNT] = { &robot.legFL(), &robot.legFR(), &robot.legRL(), &robot.legRR() };

  for ( int leg = 0; leg < LEGS_COUNT; ++leg )
  {
    motors[leg * 3 + 0] = &legs[leg]->abduction();
    motors[leg * 3 + 1] = &legs[leg]->hip();
    motors[leg * 3 + 2] = &legs[leg]->knee();
  }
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
  last_iq_request_ms = now;
  last_peaks_log_ms  = now;
  last_health_ms     = now;
  last_bus_log_ms    = now;
  last_vbus_ms       = now;

#if APP_LOG_TRACE
  logg( "TRACE,v1,baud=%lu,period_ms=%lu,mode=%d", (unsigned long)baud, (unsigned long)trace_period_ms, (int)robot.movingMode() );
  logg( "# T,seq,t_ms,motor,target_deg,actual_deg,vel_deg_s,iq_set_A,iq_A,enc_age_ms,iq_age_ms,new_mask,state,axis_error_hex,hb_age_ms" );
  logg( "# Angles: actuator OUTPUT coordinates; knee=a2=q1+q2, NOT relative knee q2. Iq: native motor sign." );
  logg( "# new_mask: bit0=encoder changed, bit1=Iq changed; age=-1 means never received; target=nan means no target." );
#endif
  logg( "# H,t_ms,mode,loop_max_us,overruns (last interval). seq increments per snapshot; gaps indicate lost log rows." );
#if APP_LOG_BATTERY
  logg( "# V,t_ms,front_bus_V,rear_bus_V: bus voltage measured by the FL hip / RL hip drive; nan = no answer within the last second." );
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

  if ( trace_period_ms != 0 )
  {
    requestNextIq( now_ms );

    if ( now_ms - last_trace_ms >= trace_period_ms )
    {
      last_trace_ms = now_ms;
      sampleAllMotors();
    }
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
  if ( now_ms - last_vbus_ms >= 1000 )
  {
    last_vbus_ms = now_ms;
    pollBusVoltage( now_ms );
  }
#endif
}

// The drives measure the bus voltage themselves; nobody asked them. One hip drive per CAN bus is enough:
// all twelve hang on the same battery, and two readings show a bad power connector on one side.
void Telemetry::pollBusVoltage( u32 now_ms )
{
  Gim6010* const probes[CAN_BUS_COUNT] = { motors[1], motors[7] }; // FL hip (front bus), RL hip (rear bus)

  takeAllMotorsSnapshot();

  float volts[CAN_BUS_COUNT];
  float lowest = NAN;

  for ( int i = 0; i < CAN_BUS_COUNT; ++i )
  {
    volts[i] = NAN;

    const unsigned slot = probes[i]->motorId();
    if ( slot >= MOTORS_COUNT )
      continue; // a leg without hardware

    // The answer to the request sent one period ago (see below).
    const BusState& bus = motors_snapshot[slot].bus;
    const bool fresh = bus.last_t != 0 && now_ms - bus.last_t <= 1500 && std::isfinite( bus.voltage );

    if ( fresh )
    {
      volts[i] = bus.voltage;
      if ( !( lowest <= volts[i] ) )
        lowest = volts[i];
    }

    probes[i]->requestBusVoltageCurrent();
  }

  logg( "V,%lu,%.2f,%.2f", (unsigned long)now_ms, volts[0], volts[1] );

  const float warn_v = APP_BATTERY_WARN_V;
  if ( warn_v > 0.0f && lowest < warn_v
    && ( last_battery_warn_ms == 0 || now_ms - last_battery_warn_ms >= 10000 ) )
  {
    last_battery_warn_ms = now_ms ? now_ms : 1;
    logErr( "Battery LOW: %.1f V (warning level %.1f V)", lowest, warn_v );
  }
}

// One read-only request per tick, alternating the CAN buses, no waiting, no catch-up.
// At the nominal 2 ms tick every motor is polled every 24 ms (~42 Hz).
void Telemetry::requestNextIq( u32 now_ms )
{
  if ( now_ms - last_iq_request_ms < 2 )
    return;

  last_iq_request_ms = now_ms;

  const u32 motor_index = (iq_cursor % 2) * 6 + iq_cursor / 2;
  motors[motor_index]->requestIq();

  iq_cursor = (iq_cursor + 1) % MOTORS_COUNT;
}

void Telemetry::sampleAllMotors()
{
  takeAllMotorsSnapshot();

  const u32 sample_ms = HAL_GetTick();
  ++trace_seq;

  for ( int i = 0; i < MOTORS_COUNT; ++i )
  {
    Gim6010& motor = *motors[i];
    const MotorState& state = motors_snapshot[motor.motorId()];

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
    logg( "T,%lu,%lu,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%ld,%ld,%u,%u,%lX,%ld",
        (unsigned long)trace_seq,
        (unsigned long)sample_ms,
        MOTOR_NAMES[i],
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
