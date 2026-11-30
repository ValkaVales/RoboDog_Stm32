#include "robot_dog.h"
#include "leg_transmission.h"
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdarg>
#include <algorithm>

#if defined(DOG_PLATFORM_STM32)
#include <MotorState/motor_state.h>
#include "main.h"
#endif


RobotDog::RobotDog( RobotDogSetup const& setup, RobotDogConfig const& config, RobotMovingMode moving_mode )
  : config ( config )

  , gait   ( DogGaitType::WALK1 )

  , moving_mode ( moving_mode )

  , leg_fl ( "Front Left" , this->config.leg_origin_fl_mm, setup.leg_fl, this->config, this->config.legJoints( DogLegId::FrontLeft  ), this->config.front_knee )
  , leg_fr ( "Front Right", this->config.leg_origin_fr_mm, setup.leg_fr, this->config, this->config.legJoints( DogLegId::FrontRight ), this->config.front_knee )
  , leg_rl ( "Rear Left"  , this->config.leg_origin_rl_mm, setup.leg_rl, this->config, this->config.legJoints( DogLegId::RearLeft   ), this->config.rear_knee  )
  , leg_rr ( "Rear Right" , this->config.leg_origin_rr_mm, setup.leg_rr, this->config, this->config.legJoints( DogLegId::RearRight  ), this->config.rear_knee  )

  , legs { &leg_fl, &leg_fr, &leg_rl, &leg_rr }

  , simple_jump_controller ( leg_fl, leg_fr, leg_rl, leg_rr )
  , slow_squat_controller  ( leg_fl, leg_fr, leg_rl, leg_rr )
  , straight_legs_controller ( leg_fl, leg_fr, leg_rl, leg_rr )
  , leg_calibration_controller ( leg_fl, leg_fr, leg_rl, leg_rr )
  , zero_calibration_controller ( leg_fl, leg_fr, leg_rl, leg_rr )

  , is_stopped ( false )
  , is_faulted ( false )
  , init_completed ( false )
  , dt_sum_s ( 0.0 )
  , gravity_ff_level ( 0.0f )
  , gravity_ff_reported ( false )
  , has_joint_offsets ( false )
{
  for ( int i = 0; i < JOINTS_COUNT; ++i )
    joint_offsets_rad[i] = 0.0f;

  for ( Real& w : resettle.weight )
    w = REAL_ONE;

  last_error[0] = '\0';
  last_error_what[0] = '\0';
  last_error_leg[0]  = '\0';
  lie_down_reason[0]  = '\0';
  hold_only_reason[0] = '\0';

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    const Real trim_mm = setup.leg_length_trim_mm[i];

    if ( !std::isfinite( trim_mm ) || std::fabs( trim_mm ) > MAX_LEG_LENGTH_TRIM_MM )
    {
      DOG_LOG_ERR( "RobotDog: length trim %0.1f mm of %s is implausible (at most +-%0.0f) - ignored", trim_mm, legs[i]->name(), MAX_LEG_LENGTH_TRIM_MM );
      continue;
    }

    legs[i]->setLengthTrimMm( trim_mm );
  }

  for ( int i = 0; i < LEGS_COUNT; ++i )
    for ( int j = 0; j < 3; ++j )
      init_shown[i][j] = InitMotorState::WAITING;

#if defined(DOG_PLATFORM_STM32)
  // Every drive's log lines say which leg and joint it is: "Front Left knee (CAN0 #5)" (the node ids repeat on the two buses).
  for ( RobotDog_Leg* leg : legs )
    leg->motors().nameDrives( leg->name() );
#endif
}

RobotDog::~RobotDog()
{
}


#if defined(DOG_PLATFORM_STM32)
// After a fault (see serviceFault()): how often IDLE is repeated to the drives that do not confirm it, and how often that is reported.
static const u32 DISARM_RETRY_PERIOD_MS  =  250;
static const u32 DISARM_REPORT_PERIOD_MS = 5000;
#endif


void RobotDog::setMovingMode( RobotMovingMode mode )
{
  DOG_LOG( "RobotDog::setMovingMode( %d : %s )", (int)mode, modeName( mode ) );
  moving_mode = mode;
}

bool RobotDog::fail( char const* what, char const* leg_name )
{
  const bool first_fault = !is_faulted;

  // Keep the FIRST cause: everything after it is a consequence.
  if ( first_fault )
  {
    snprintf( last_error, sizeof(last_error), "%s (leg %s)", what, leg_name );
    snprintf( last_error_what, sizeof(last_error_what), "%s", what );
    snprintf( last_error_leg , sizeof(last_error_leg ), "%s", leg_name );
  }

  // A robot that was up and running comes down gently first. Planned BEFORE the transition flags are cleared (in stop()):
  // the plan wants to know what every leg was carrying at this very moment.
  // Already stopped - an earlier fault, a lie down in progress or done: whatever is going on simply goes on.
  const bool landing = !is_stopped && startFaultLanding();

  DOG_LOG_ERR( "RobotDog: %s FAILED (leg %s) - %s", what, leg_name,
               landing              ? "lowering the body, then disarming"
             : fault_landing.active ? "the body is already on its way down"
             :                        "disarming everything" );

  is_faulted = true;
  stop();

  return false;
}

void RobotDog::stop()
{
  is_stopped = true;
  transition.active = false;
  transition.pending = false;
  transition.resettle = false;
  resettle.phase = FootResettle::Phase::IDLE; // the landing has already taken the support weights (legSupportWeight()) from it

  // Still lowering (a failure while a landing runs changes nothing): the drives are released when it ends.
  if ( !fault_landing.active )
    finishFault();
}

bool RobotDog::requestLieDown( char const* why )
{
  if ( !why )
    why = "";

  // Already down or on the way - fine. Faulted - the fault has done the same thing; said quietly: this is the button people hammer.
  if ( is_stopped )
    return !is_faulted;

  if ( !init_completed )
  {
    DOG_LOG_ERR( "RobotDog::requestLieDown( %s ): refused - the robot has not been started", why );
    return false;
  }

  snprintf( lie_down_reason, sizeof(lie_down_reason), "%s", why );

  // Planned BEFORE the transition flags are cleared, exactly as after a fault (see fail()).
  const bool landing = startFaultLanding();

  if ( landing )
    DOG_LOG( "RobotDog: lying down (%s) - lowering the body, then disarming", why );
  else
    DOG_LOG_ERR( "RobotDog: lying down (%s) - the body CANNOT be lowered, disarming at once", why );

  stop();
  return true;
}

void RobotDog::abortNow( char const* why )
{
  if ( !why )
    why = "";

  if ( !is_faulted )
  {
    snprintf( last_error, sizeof(last_error), "%s", why );
    snprintf( last_error_what, sizeof(last_error_what), "%s", why );
    snprintf( last_error_leg , sizeof(last_error_leg ), "-" );
  }

  DOG_LOG_ERR( "RobotDog: %s - disarming everything at once", why );

  is_faulted = true;
  fault_landing.active = false; // a landing in progress included: asked to let go, it lets go
  stop();
}

void RobotDog::restrictToHold( char const* why )
{
  if ( !why || !why[0] )
  {
    if ( hold_only_reason[0] )
      DOG_LOG( "RobotDog: every mode is allowed again (was HOLD only: %s)", hold_only_reason );

    hold_only_reason[0] = '\0';
    return;
  }

  if ( strncmp( hold_only_reason, why, sizeof(hold_only_reason) - 1 ) == 0 )
    return; // already, for the same reason

  snprintf( hold_only_reason, sizeof(hold_only_reason), "%s", why );
  DOG_LOG( "RobotDog: HOLD only from now on (%s)", hold_only_reason );

  // Out of whatever it is doing or about to do; a walk finishes its steps first.
  if ( !is_stopped && requestedMode() != RobotMovingMode::HOLD )
    requestMovingMode( RobotMovingMode::HOLD );
}

void RobotDog::finishFault()
{
  fault_landing.active = false;

  disarmAllLegs();

#if defined(DOG_PLATFORM_STM32)
  // The first check comes one retry period from now: the heartbeats need a moment to show the new state.
  // The first report of drives that do not confirm - a second from now, i.e. after a few retries.
  disarm_retry_ms  = HAL_GetTick();
  disarm_report_ms = disarm_retry_ms - DISARM_REPORT_PERIOD_MS + 1000;
  disarm_confirmed = false;
#endif
}

void RobotDog::serviceFault()
{
#if defined(DOG_PLATFORM_STM32)
  if ( !is_stopped || fault_landing.active ) // still lowering the body: nothing has been asked to go IDLE yet
    return;

  if ( HAL_GetTick() - disarm_retry_ms < DISARM_RETRY_PERIOD_MS )
    return;

  // The time is read AFTER the snapshot: a heartbeat that arrives in between would otherwise be "from the future",
  // and its drive would be counted as silent.
  takeAllMotorsSnapshot();
  const u32 now = HAL_GetTick();

  disarm_retry_ms = now;

  int armed  = 0;
  int silent = 0;
  for ( RobotDog_Leg* leg : legs )
    leg->motors().retryDisarm( now, armed, silent );

  if ( armed == 0 && silent == 0 )
  {
    if ( !disarm_confirmed )
    {
      disarm_confirmed = true;
      DOG_LOG( "RobotDog: every drive confirms IDLE" );
    }
    return;
  }

  // Not all of them. Reported at once if they HAD all confirmed before (a drive came back armed, or went silent), otherwise every few seconds.
  if ( !disarm_confirmed && now - disarm_report_ms < DISARM_REPORT_PERIOD_MS )
    return;

  disarm_confirmed = false;
  disarm_report_ms = now;

  // A drive that answers and is NOT idle is the dangerous case: an error, so it reaches the screen.
  // Silent drives are only logged: usually they are the cause of the fault itself, and repeating that would push the cause off the screen.
  if ( armed > 0 )
    DOG_LOG_ERR( "RobotDog: %d drive(s) still NOT IDLE after the stop (%d silent) - IDLE is being repeated", armed, silent );
  else
    DOG_LOG( "RobotDog: %d drive(s) silent after the stop, IDLE not confirmed - the request is being repeated", silent );
#endif
}

bool RobotDog::init()
{
  init_error_shown = false;

  const bool ok = initRobot();

  logDriveAngles( ok ? "at the end of init" : "where init stopped" );

  if ( init_progress )
  {
    if ( !ok && !init_error_shown )
      init_progress->error( last_error ); // a failure after the drives (a mode's start): its cause, as the status line has it
    init_progress->finished( ok );
  }

  return ok;
}

// Every drive, one line each: what it reads (UART only - too long for the screen). At the start the drives may have only just powered up
// together with the board: up to a second is given for the first encoder frames.
void RobotDog::logDriveAngles( char const* when )
{
#if defined(DOG_PLATFORM_STM32)
  RobotDog_Leg* const all[LEGS_COUNT] = { &leg_fl, &leg_fr, &leg_rl, &leg_rr };

  const u32 t0 = HAL_GetTick();
  for ( ;; )
  {
    bool all_in = true;
    for ( RobotDog_Leg* leg : all )
      if ( leg->isActive() )
        for ( int j = 0; j < 3; ++j )
          all_in = all_in && leg->motors().drive( j ).hasEncoderData();

    if ( all_in || HAL_GetTick() - t0 >= 1000 )
      break;
    HAL_Delay( 10 );
  }

  DOG_LOG( "---- Drive angles %s (own = the drive's angle with its sign, before the addon; joint = own - addon = what the robot uses):", when );
  for ( RobotDog_Leg* leg : all )
    if ( leg->isActive() )
      for ( int j = 0; j < 3; ++j )
        leg->motors().drive( j ).logAngle( "  " );
#else
  (void)when;
#endif
}

#if defined(DOG_PLATFORM_STM32)
static char const* const ANGLE_LEG  [LEGS_COUNT] = { "FL", "FR", "RL", "RR" };
static char const* const ANGLE_JOINT[3]          = { "abd", "hip", "knee" };
#endif

void RobotDog::trackDriveAngles()
{
#if defined(DOG_PLATFORM_STM32)
  RobotDog_Leg* const all[LEGS_COUNT] = { &leg_fl, &leg_fr, &leg_rl, &leg_rr };
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !all[i]->isActive() )
      continue;

    for ( int j = 0; j < 3; ++j )
    {
      float pos = 0.0f, vel = 0.0f;
      u32   age = 0;
      if ( all[i]->motors().drive( j ).readRawEstimates( pos, vel, age ) )
      {
        raw_seen_frame[i][j] = true;
        if ( pos != 0.0f || vel != 0.0f )
          raw_seen_nonzero[i][j] = true;
      }

      float own = 0.0f, joint = 0.0f;
      if ( !all[i]->motors().drive( j ).readAnglesDeg( own, joint ) )
        continue;

      if ( !angles_seen_any[i][j] )
      {
        angles_seen_any[i][j] = true;
        angles_seen_min[i][j] = angles_seen_max[i][j] = joint;
      }
      angles_seen_min[i][j] = std::min( angles_seen_min[i][j], joint );
      angles_seen_max[i][j] = std::max( angles_seen_max[i][j], joint );
    }
  }
#endif
}

void RobotDog::logDriveAnglesTable()
{
#if defined(DOG_PLATFORM_STM32)
  RobotDog_Leg* const all[LEGS_COUNT] = { &leg_fl, &leg_fr, &leg_rl, &leg_rr };

  DOG_LOG( "ANGLES at %lu ms (deg, own -> joint; own = the drive's angle with its sign, before the addon; joint = own - addon)",
           (unsigned long)HAL_GetTick() );

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !all[i]->isActive() )
      continue;

    char line[160];
    int  n = snprintf( line, sizeof(line), "  %s ", ANGLE_LEG[i] );

    for ( int j = 0; j < 3 && n < (int)sizeof(line); ++j )
    {
      float own = 0.0f, joint = 0.0f;
      n += all[i]->motors().drive( j ).readAnglesDeg( own, joint )
         ? snprintf( line + n, sizeof(line) - n, " %s %+8.2f -> %+8.2f %s", ANGLE_JOINT[j], own, joint, j < 2 ? "|" : "" )
         : snprintf( line + n, sizeof(line) - n, " %s %-21s %s", ANGLE_JOINT[j], "no data", j < 2 ? "|" : "" );
    }
    DOG_LOG( "%s", line );
  }
#endif
}

void RobotDog::logDriveAngleRanges()
{
#if defined(DOG_PLATFORM_STM32)
  RobotDog_Leg* const all[LEGS_COUNT] = { &leg_fl, &leg_fr, &leg_rl, &leg_rr };

  DOG_LOG( "ANGLE RANGES seen so far (joint, deg):" );
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !all[i]->isActive() )
      continue;

    char line[160];
    int  n = snprintf( line, sizeof(line), "  %s", ANGLE_LEG[i] );
    for ( int j = 0; j < 3 && n < (int)sizeof(line); ++j )
      n += angles_seen_any[i][j]
         ? snprintf( line + n, sizeof(line) - n, "  %s [%+0.1f .. %+0.1f]", ANGLE_JOINT[j], angles_seen_min[i][j], angles_seen_max[i][j] )
         : snprintf( line + n, sizeof(line) - n, "  %s [--]", ANGLE_JOINT[j] );
    DOG_LOG( "%s", line );
  }
#endif
}

#if defined(DOG_PLATFORM_STM32)
// Both the ODESC (ODrive 0.5.6) and the GIM6010 firmware (SteadyWin, "0.6.x" by its version number, but its object tree is ODrive 0.5's:
// axis.error, motor.error, encoder.error, as odrivetool dumps it) answer the ODrive 0.5 CAN requests - the same error registers on all 12.
static bool isOdrive05Joint( int /*joint*/ ) { return true; }
#endif

void RobotDog::requestDriveDiagnostics()
{
#if defined(DOG_PLATFORM_STM32)
  RobotDog_Leg* const all[LEGS_COUNT] = { &leg_fl, &leg_fr, &leg_rl, &leg_rr };
  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( all[i]->isActive() )
      for ( int j = 0; j < 3; ++j )
        all[i]->motors().drive( j ).requestDiagnostics( isOdrive05Joint( j ) );
#endif
}

void RobotDog::logDriveDiagnostics()
{
#if defined(DOG_PLATFORM_STM32)
  RobotDog_Leg* const all[LEGS_COUNT] = { &leg_fl, &leg_fr, &leg_rl, &leg_rr };

  DOG_LOG( "DRIVE DATA at %lu ms: the last encoder frame as received [its bits], heartbeat, bus voltage, the drive's own error registers "
           "(-- = no answer)", (unsigned long)HAL_GetTick() );

  int gims = 0, gims_zero = 0, abds = 0, abds_zero = 0;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !all[i]->isActive() )
      continue;

    for ( int j = 0; j < 3; ++j )
    {
      const bool zero_only = raw_seen_frame[i][j] && !raw_seen_nonzero[i][j];
      if ( raw_seen_frame[i][j] )
      {
        if ( j == 0 ) { ++abds; abds_zero += zero_only ? 1 : 0; }
        else                        { ++gims; gims_zero += zero_only ? 1 : 0; }
      }

      all[i]->motors().drive( j ).logDiagnostics( isOdrive05Joint( j ),
          !raw_seen_frame[i][j] ? "no encoder frame seen" : zero_only ? "ONLY 0.0 / 0.0 since the fault loop began" : "real values seen" );
    }
  }

  if ( gims_zero > 0 || abds_zero > 0 )
    DOG_LOG( "DRIVE DATA: %d of %d GIM drives and %d of %d abduction drives have sent ONLY position 0.0 and speed 0.0 - "
             "ODrive sends exactly that when it has no position estimate. Turn such a joint by hand: if it stays 0.0, the drive itself is "
             "not estimating (its encoder or its configuration), whatever the legs and the belts are like.",
             gims_zero, gims, abds_zero, abds );
#endif
}

// Four-leg startup is a staged *robot* operation, not four blocking leg.init() calls.
// The loops below do NOT require an RTOS: IRQs keep updating the 12 motor states.
// Drive by drive, it says which one it is working on - in the log ("Startup: Front Left knee (CAN0 #5): reset") and on the screen
// (init_progress): a drive that does not answer is named, so the plug or the cable to check is known.
bool RobotDog::initRobot()
{
  DOG_LOG( "\nRobotDog::init() -------------" );

  logDriveAngles( "at the start of init" );

  initShowAll();

  init_completed = false; // until the very end: a failure in here is disarmed at once, there is nothing to lower yet

  // The gait needs the leg pivots to rotate foot targets about the body centre (slope adaptation).
  // Origins are DESIGN-frame millimetres; the gait works in metres about the same origin,
  // and the body-attitude rotation only cares about the offsets between legs, so no CoM correction here.
  {
    std::array<Vector3, LEGS_COUNT> origins;
    origins[ (int)DogLegId::FrontLeft  ] = leg_fl.legOriginBodyMm() / MILLIMETERS_IN_METER;
    origins[ (int)DogLegId::FrontRight ] = leg_fr.legOriginBodyMm() / MILLIMETERS_IN_METER;
    origins[ (int)DogLegId::RearLeft   ] = leg_rl.legOriginBodyMm() / MILLIMETERS_IN_METER;
    origins[ (int)DogLegId::RearRight  ] = leg_rr.legOriginBodyMm() / MILLIMETERS_IN_METER;
    gait.setLegOrigins( origins );
  }

  // The gaits stand the body centred on its centre of mass (RobotDogConfig::com_x_mm).
  gait.setComOffset( Vector3( config.com_x_mm, config.com_y_mm, 0.0f ) / MILLIMETERS_IN_METER );

#if 0
  // The calibrations need the leg in closed loop, and the staged start below has not run yet.
  if ( !leg_fl.legacyInit() )
    return fail( "legacyInit() for calibration", leg_fl.name() );

  RobotDog_Leg::HipZeroCalibParams hp;
  //hp.q1_at_mid_deg     = 15.0f;   // <- insert after the measuring pass
  //hp.expected_span_deg = 150.0f;  // <- and this too

  if ( !leg_fl.calibrateHipZero( hp ) )
    return fail( "hip zero calibration", leg_fl.name() );

  // One-time, on a stand, to remove expected_span_deg and the new addon:
  RobotDog_Leg::ShinZeroCalibParams p;
  p.expected_span_deg  = 0.0f;   // first, measuring run
  p.max_zero_shift_deg = 0.0f;

  if ( !leg_fl.calibrateShinZero( p ) )
    return fail( "shin zero calibration", leg_fl.name() );
#endif

#if 0
  // Free moving leg
  RobotDog_Leg::FreeJogParams jog;
  leg_fl.jogFree( jog );
  return true;
#endif

#if defined(DOG_PLATFORM_STM32)
  // Stage 1: reset and confirm IDLE on all 8 hip/knee motors, one at a time.
  initStage( 1, "reset hip / knee" );
  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( legs[i]->isActive() )
      for ( int j = 1; j <= 2; ++j )
        if ( !initResetDrive( i, j ) )
          return false;

  // Abduction controllers also need to be reset before starting calibration.
  initStage( 2, "reset abduction" );
  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( legs[i]->isActive() && !initResetDrive( i, 0 ) )
      return false;

  // Stage 3: *issue* all index commands, without waiting after each request.
  // We require the heartbeat transition INDEX_SEARCH -> IDLE after the command.
  initStage( 3, "abduction index search" );

  u32 previous_hb_time[LEGS_COUNT] = {};
  //bool index_search_seen[LEGS_COUNT] = {};
  bool index_search_finished[LEGS_COUNT] = {};

  takeAllMotorsSnapshot();

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( leg->isActive() )
      previous_hb_time[i] = motors_snapshot[leg->abduction().motorId()].heartbeat.last_t;
  }

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !legs[i]->isActive() )
      continue;

    initMotor( i, 0, InitMotorState::WORKING );
    initNote( "%s: index search", legs[i]->abduction().tag() );

    if ( !legs[i]->abduction().requestEncoderIndexSearch() )
      return initFailed( i, 0, "start index search" );
  }

  // A SINGLE deadline for all four axes. No serial 10s waits.
  const u32 index_t0 = HAL_GetTick();
  while ( HAL_GetTick() - index_t0 < 12000 )
  {
    takeAllMotorsSnapshot();
    const u32 now = HAL_GetTick();
    bool all_done = true;

    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      RobotDog_Leg* leg = legs[i];
      if ( !leg->isActive() )
        continue;

      const MotorState& m = motors_snapshot[leg->abduction().motorId()];

      if ( m.heartbeat.last_t != 0 && now - m.heartbeat.last_t <= MAX_HEARTBEAT_AGE_MS )
      {
        if ( m.heartbeat.axis_error != 0 )
        {
          DOG_LOG_ERR( "Index search %s: axis error 0x%08lX", leg->abduction().tag(), m.heartbeat.axis_error );
          return initFailed( i, 0, "index search fault" );
        }

        if ( m.heartbeat.last_t != previous_hb_time[i] )
        {
          //if ( m.heartbeat.axis_state == (u8)Gim6010_AxisState::ENCODER_INDEX_SEARCH )
          //  index_search_seen[i] = true;

          if ( /*index_search_seen[i] &&*/ m.heartbeat.axis_state == (u8)Gim6010_AxisState::IDLE && !index_search_finished[i] )
          {
            index_search_finished[i] = true;
            initMotor( i, 0, InitMotorState::OK );
            DOG_LOG( "Startup: %s: index search done in %lu ms", leg->abduction().tag(), (unsigned long)( now - index_t0 ) );
          }
        }
      }

      if ( !index_search_finished[i] )
        all_done = false;
    }

    if ( all_done )
      break;

    HAL_Delay( 10 );
  }

  // Every one that did not finish is named and shown; the first of them latches the fault.
  int index_failed_leg = -1;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( leg->isActive() && !index_search_finished[i] )
    {
      DOG_LOG_ERR( "Index timeout %s - no IDLE after the index search within 12 s", leg->abduction().tag() );
      initMotor( i, 0, InitMotorState::FAILED );
      if ( index_failed_leg < 0 )
        index_failed_leg = i;
    }
  }
  if ( index_failed_leg >= 0 )
    return initFailed( index_failed_leg, 0, "index search timeout" );

  // Before the zero check: does every drive actually report a position?
  if ( !checkDrivesSendPositions() )
    return false;

  // Stage 4: no axis is armed yet. Set low current/speed limits, unwrap
  // absolute GIM encoders with the appropriate FRONT/REAR limits, hold pos.
  initStage( 4, "configure (IDLE)" );
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !legs[i]->isActive() )
      continue;

    initLegMotors( i, InitMotorState::WORKING );
    initNote( "%s: limits, position mode, zero", legs[i]->name() );

    if ( !legs[i]->motors().prepareForClosedLoop() )
      return initLegFailed( i, "prepare closed loop" );

    initLegMotors( i, InitMotorState::OK );
  }

  // Stage 5: issue all 12 CLOSED_LOOP requests and wait for all collectively.
  takeAllMotorsSnapshot();
  u32 previous_closed_hb[MOTORS_COUNT] = {};
  for ( RobotDog_Leg* leg : legs )
    if ( leg->isActive() )
    {
      Gim6010* motors3[3] = { &leg->abduction(), &leg->hip(), &leg->knee() };
      for ( Gim6010* motor : motors3 )
        previous_closed_hb[motor->motorId()] = motors_snapshot[motor->motorId()].heartbeat.last_t;
    }

  initStage( 5, "enable (closed loop)" );
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !legs[i]->isActive() )
      continue;

    for ( int j = 0; j < 3; ++j )
    {
      initMotor( i, j, InitMotorState::WORKING );
      if ( !legs[i]->motors().drive( j ).requestStateClosedLoop() )
        return initFailed( i, j, "request closed loop" );
    }
  }
  initNote( "waiting for %d drives to arm", activeLegsCount( legs ) * 3 );

  bool all_armed = false;
  bool armed_now[LEGS_COUNT][3] = {};
  const u32 arm_t0 = HAL_GetTick();
  while ( HAL_GetTick() - arm_t0 < 3500 )
  {
    takeAllMotorsSnapshot();

    const u32 now = HAL_GetTick();
    all_armed = true;

    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      if ( !legs[i]->isActive() )
        continue;

      for ( int j = 0; j < 3; ++j )
      {
        Gim6010& motor = legs[i]->motors().drive( j );
        const u8 id = motor.motorId();
        const auto& hb = motors_snapshot[id].heartbeat;

        if ( hb.last_t != 0
          && now - hb.last_t <= MAX_HEARTBEAT_AGE_MS
          && hb.axis_error != 0
          )
        {
          DOG_LOG_ERR( "Arm fault: %s error 0x%08lX", motor.tag(), hb.axis_error );
          return initFailed( i, j, "arm fault" );
        }

        const bool armed = !( hb.last_t == previous_closed_hb[id]
                           || hb.last_t == 0
                           || now - hb.last_t > MAX_HEARTBEAT_AGE_MS
                           || hb.axis_state != (u8)Gim6010_AxisState::CLOSED_LOOP_CONTROL );

        if ( armed != armed_now[i][j] )
        {
          armed_now[i][j] = armed;
          initMotor( i, j, armed ? InitMotorState::OK : InitMotorState::WORKING );
        }

        if ( !armed )
          all_armed = false;
      }
    }

    if ( all_armed )
      break;

    HAL_Delay( 10 );
  }

  if ( !all_armed )
  {
    // Every drive that is not in closed loop is named, with what its heartbeat says - none at all usually means the plug or the cable.
    takeAllMotorsSnapshot();
    const u32 now = HAL_GetTick();
    int first_leg = -1, first_joint = -1;

    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      if ( !legs[i]->isActive() )
        continue;

      for ( int j = 0; j < 3; ++j )
      {
        if ( armed_now[i][j] )
          continue;

        Gim6010& motor = legs[i]->motors().drive( j );
        const auto& hb = motors_snapshot[motor.motorId()].heartbeat;

        if ( hb.last_t == 0 )
          DOG_LOG_ERR( "Startup: %s - no heartbeat at all", motor.tag() );
        else if ( now - hb.last_t > MAX_HEARTBEAT_AGE_MS )
          DOG_LOG_ERR( "Startup: %s - silent for %lu ms", motor.tag(), (unsigned long)( now - hb.last_t ) );
        else if ( hb.last_t == previous_closed_hb[motor.motorId()] )
          DOG_LOG_ERR( "Startup: %s - no heartbeat since the request", motor.tag() );
        else
          DOG_LOG_ERR( "Startup: %s - state %u, not closed loop", motor.tag(), (unsigned)hb.axis_state );

        initMotor( i, j, InitMotorState::FAILED );
        if ( first_leg < 0 )
        {
          first_leg   = i;
          first_joint = j;
        }
      }
    }

    return initFailed( first_leg, first_joint, "closed loop timeout" );
  }

  // setStateClosedLoop invalidates command caches. Refresh hold targets before moving.
  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( !legs[i]->motors().confirmHold() )
      return initLegFailed( i, "confirm hold" );

  for ( RobotDog_Leg* leg : legs )
    leg->initControllerData();

  // Stage 6: ALL legs ramp TOGETHER to a non-singular standing pose, then
  // wait with a single deadline for the whole dog.
  initStage( 6, "stand up" );
  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( legs[i]->isActive() )
      initLegMotors( i, InitMotorState::WORKING );
  initNote( "all legs to the stand pose" );

  if ( !moveAllLegsToStand() )
    return initFailed( -1, -1, "stand pose / arrival" );

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !legs[i]->isActive() )
      continue;

    if ( !legs[i]->motors().applyRunLimits() )
      return initLegFailed( i, "apply run limits" );

    initLegMotors( i, InitMotorState::OK );
  }
  initNote( "standing" );

#else
  // Desktop/simulation backend keeps its original initialization semantics.
  for ( RobotDog_Leg* leg : legs )
    leg->initControllerData();

  const phys::JointAngles zero_q = phys::JointAngles::fromDeg( 0.0, 0.0, 0.0 );
  for ( RobotDog_Leg* leg : legs )
  {
    if ( !leg->isActive() )
      continue;

    if ( !leg->motors().moveToJointAnglesSlowly( zero_q, 100.0f ) )
      return fail( "moveToJointAnglesSlowly( zero_q )", leg->name() );
  }
#endif

  // It needs the robot on the floor, and init() runs on the stand.
  if ( moving_mode == RobotMovingMode::LEG_CALIBRATION )
  {
    DOG_LOG( "RobotDog: the leg calibration is started from the menu, with the robot on the floor - starting in Hold" );
    moving_mode = RobotMovingMode::HOLD;
  }

  if ( moving_mode == RobotMovingMode::SIMPLE_JUMPING && !initSimpleJump() )
    return fail( "initSimpleJump()", "-" );

  if ( moving_mode == RobotMovingMode::SLOW_SQUAT && !initSlowSquat() )
    return fail( "initSlowSquat()", "-" );

  if ( moving_mode == RobotMovingMode::STRAIGHT_LEGS && !initStraightLegs() )
    return fail( "initStraightLegs()", "-" );

  // init() runs on the stand, the feet in the air - exactly where the zero calibration wants the robot.
  if ( moving_mode == RobotMovingMode::ZERO_CALIBRATION && !initZeroCalibration() )
    return fail( "initZeroCalibration()", "-" );

  init_completed = true;
  return true;
}

// ------------------------------------------------------------------------------------------------- the start-up's report

static char const* const INIT_JOINT_NAMES[3] = { "abduction", "hip", "knee" };
static const int         INIT_STAGES = 6;

void RobotDog::initShowAll()
{
  for ( int i = 0; i < LEGS_COUNT; ++i )
    for ( int j = 0; j < 3; ++j )
    {
      init_shown[i][j] = legs[i]->isActive() ? InitMotorState::WAITING : InitMotorState::NOT_USED;
      if ( init_progress )
        init_progress->motor( i, j, init_shown[i][j] );
    }
}

// The drives' states carry over from stage to stage: green = fine so far, yellow = the one being worked on (or waited for) now,
// grey = not reached yet, red = failed.
void RobotDog::initStage( int number, char const* title )
{
  DOG_LOG( "---- Startup %d/%d: %s", number, INIT_STAGES, title );

  if ( init_progress )
    init_progress->stage( number, INIT_STAGES, title );
}

void RobotDog::initMotor( int leg, int joint, InitMotorState state )
{
  if ( leg < 0 || leg >= LEGS_COUNT || joint < 0 || joint >= 3 )
    return;

  if ( init_shown[leg][joint] == state )
    return;

  init_shown[leg][joint] = state;
  if ( init_progress )
    init_progress->motor( leg, joint, state );
}

void RobotDog::initLegMotors( int leg, InitMotorState state )
{
  for ( int j = 0; j < 3; ++j )
    initMotor( leg, j, state );
}

void RobotDog::initNote( char const* fmt, ... )
{
  char text[80];
  va_list args;
  va_start( args, fmt );
  vsnprintf( text, sizeof(text), fmt, args );
  va_end( args );

  DOG_LOG( "Startup: %s", text );
  if ( init_progress )
    init_progress->note( text );
}

bool RobotDog::initFailed( int leg, int joint, char const* what )
{
  const bool has_leg   = leg   >= 0 && leg   < LEGS_COUNT;
  const bool has_drive = has_leg && joint >= 0 && joint < 3;

  // Who: the drive by its name ("Front Left knee (CAN0 #5)"), or the leg, or nobody in particular.
  char who[48] = "";
#if defined(DOG_PLATFORM_STM32)
  if ( has_drive )
    snprintf( who, sizeof(who), "%s", legs[leg]->motors().drive( joint ).tag() );
#else
  if ( has_drive )
    snprintf( who, sizeof(who), "%s %s", legs[leg]->name(), INIT_JOINT_NAMES[joint] );
#endif
  else if ( has_leg )
    snprintf( who, sizeof(who), "%s", legs[leg]->name() );

  DOG_LOG_ERR( "Startup: %s%s%s FAILED", who, who[0] ? " - " : "", what );

  // The screen: the culprit red, and nothing else "working" any more. A failure of no drive in particular (the stand-up as a whole)
  // turns red what was being worked on.
  for ( int i = 0; i < LEGS_COUNT; ++i )
    for ( int j = 0; j < 3; ++j )
    {
      const bool culprit = has_drive ? ( i == leg && j == joint )
                         : has_leg   ? ( i == leg && legs[i]->isActive() )
                         :             init_shown[i][j] == InitMotorState::WORKING;
      if ( culprit )
        initMotor( i, j, InitMotorState::FAILED );
      else if ( init_shown[i][j] == InitMotorState::WORKING )
        initMotor( i, j, InitMotorState::WAITING );
    }

  if ( init_progress )
  {
    char text[80];
    snprintf( text, sizeof(text), "%s%s%s", who, who[0] ? ": " : "", what );
    init_progress->error( text );
    init_error_shown = true;
  }

  // The status line has room for little: the leg (as its initials) and what failed, the joint first - "FAULT FL knee reset".
  char what_joint[48];
  if ( has_drive )
    snprintf( what_joint, sizeof(what_joint), "%s %s", INIT_JOINT_NAMES[joint], what );
  else
    snprintf( what_joint, sizeof(what_joint), "%s", what );

  return fail( what_joint, has_leg ? legs[leg]->name() : "-" );
}

#if defined(DOG_PLATFORM_STM32)
bool RobotDog::initResetDrive( int leg, int joint )
{
  Gim6010& drive = legs[leg]->motors().drive( joint );

  initMotor( leg, joint, InitMotorState::WORKING );
  initNote( "%s: reset", drive.tag() );

  if ( !drive.reset() )
    return initFailed( leg, joint, "reset" );

  initMotor( leg, joint, InitMotorState::OK );
  return true;
}

bool RobotDog::initLegFailed( int leg, char const* what )
{
  return initFailed( leg, legs[leg]->motors().failedJoint(), what );
}

// ODrive firmware (both 0.5.x and 0.6.x) sends Get_Encoder_Estimates with position 0.0 and speed 0.0 when it has NO estimate - the frames
// keep coming, fresh, and look perfectly normal. The range check that follows would then judge the addon alone ("angle out of range"),
// and a drive that passed it would be held at a position that is not where its joint is.
// The hips and knees have absolute encoders: a real reading is never exactly 0.0 for 300 ms, so such a drive stops the start-up, named.
// The abductions count from their index (ODESC, incremental): right after the index search an exact 0.0 can be real - a note only.
bool RobotDog::checkDrivesSendPositions()
{
  const u32 WINDOW_MS = 300;

  bool frame  [LEGS_COUNT][3] = {};
  bool nonzero[LEGS_COUNT][3] = {};

  const u32 t0 = HAL_GetTick();
  while ( HAL_GetTick() - t0 < WINDOW_MS )
  {
    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      if ( !legs[i]->isActive() )
        continue;

      for ( int j = 0; j < 3; ++j )
      {
        float pos = 0.0f, vel = 0.0f;
        u32   age = 0;
        if ( !legs[i]->motors().drive( j ).readRawEstimates( pos, vel, age ) || age > 100 )
          continue; // silence is reported by the range check itself ("no fresh encoder data")

        frame[i][j] = true;
        if ( pos != 0.0f || vel != 0.0f )
          nonzero[i][j] = true;
      }
    }
    HAL_Delay( 10 );
  }

  int gims = 0, zero_gims = 0, first_leg = -1, first_joint = -1;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !legs[i]->isActive() )
      continue;

    for ( int j = 0; j < 3; ++j )
    {
      if ( !frame[i][j] || nonzero[i][j] )
      {
        if ( frame[i][j] && j > 0 )
          ++gims;
        continue;
      }

      Gim6010& drive = legs[i]->motors().drive( j );
      if ( j == 0 )
      {
        DOG_LOG( "Startup: %s: position 0.0 and speed 0.0 in every frame for %lu ms - fine right after the index search, "
                 "suspicious if it stays so", drive.tag(), (unsigned long)WINDOW_MS );
        continue;
      }

      ++gims;
      ++zero_gims;
      DOG_LOG_ERR( "Startup: %s sends position 0.0 and speed 0.0 in every frame (%lu ms) - the drive has NO position estimate",
                   drive.tag(), (unsigned long)WINDOW_MS );
      initMotor( i, j, InitMotorState::FAILED );
      if ( first_leg < 0 )
      {
        first_leg   = i;
        first_joint = j;
      }
    }
  }

  if ( zero_gims == 0 )
    return true;

  if ( zero_gims == 1 )
    return initFailed( first_leg, first_joint, "no position (sends 0.0)" );

  DOG_LOG_ERR( "Startup: %d of %d hip/knee drives send position 0.0 - the cause is in the drives (their encoders or their "
               "configuration), not in the legs or the belts", zero_gims, gims );
  return initFailed( -1, -1, zero_gims == gims ? "ALL drives send position 0.0" : "drives send position 0.0" );
}
#endif

#if defined(DOG_PLATFORM_STM32)
bool RobotDog::moveAllLegsToStand()
{
  struct StandTarget
  {
    phys::JointAngles start;
    phys::JointAngles end;
    bool enabled = false;
  } targets[LEGS_COUNT];

  // The neutral foot location: config.startup_stand_foot_m (see the table at RobotDogConfig::RobotDogConfig()).
  // 159 + 139 mm segments with hip_offset.z = -60 mm, foot at -338 mm -> q1 = -19.7 deg, q2 = +42.3 deg.
  const Vector3 stand_foot = config.startup_stand_foot_m;
  const Real speed_deg_s = 40.0f;    // bound physical *actuator* speeds
  const u32 step_ms = 20;
  Real max_drive_delta_deg = 0.0f;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    targets[i].enabled = true;

    if ( !leg->motors().readJointAnglesRad( targets[i].start ) )
      return false;

    // Soft limits sit INSIDE the mechanical stops, so a leg folded against a stop at power-on is legitimately a few degrees outside them.
    // Accept the same tolerance alignZeroToJointRange() accepted while unwrapping; anything further means a broken zero.
    const Real START_TOLERANCE_RAD = DEG2RAD( 10.0f );
    LegKinematics const& kin = leg->kinematics();

    if ( kin.limits0().angleError( targets[i].start.q0 ) > START_TOLERANCE_RAD
      || kin.limits1().angleError( targets[i].start.q1 ) > START_TOLERANCE_RAD
      || kin.limits2().angleError( targets[i].start.q2 ) > START_TOLERANCE_RAD
      )
    {
      DOG_LOG_ERR( "Stand leg %s: START too far outside limits (q0=%0.1f q1=%0.1f q2=%0.1f)", leg->name(), RAD2DEG(targets[i].start.q0), RAD2DEG(targets[i].start.q1), RAD2DEG(targets[i].start.q2) );
      return false;
    }

    if ( !leg->calcJointAnglesForFootTarget( stand_foot, targets[i].end )
      || !leg->kinematics().isInsideLimits( targets[i].end ) )
      return false;

    const auto a = LegTransmission::jointToActuatorRad( targets[i].start );
    const auto b = LegTransmission::jointToActuatorRad( targets[i].end );
    max_drive_delta_deg = std::max( max_drive_delta_deg, RAD2DEG(std::fabs( b.a0 - a.a0 )) );
    max_drive_delta_deg = std::max( max_drive_delta_deg, RAD2DEG(std::fabs( b.a1 - a.a1 )) );
    max_drive_delta_deg = std::max( max_drive_delta_deg, RAD2DEG(std::fabs( b.a2 - a.a2 )) );

    DOG_LOG( "Stand leg %d: q0=%0.1f q1=%0.1f q2=%0.1f deg",
      i, RAD2DEG(targets[i].end.q0), RAD2DEG(targets[i].end.q1), RAD2DEG(targets[i].end.q2) );
  }

  // Quintic smoothstep derivative peaks at 1.875: scale time so no actual actuator exceeds the 40 deg/s commissioning ceiling.
  const Real duration_s = std::max<Real>( Real(0.4), Real(1.875) * max_drive_delta_deg / speed_deg_s );
  const int steps = std::max( 1, (int)std::ceil( duration_s * 1000.0f / step_ms ) );
  DOG_LOG( "Stand ramp: %d steps / 20ms, max drive delta %0.1f deg", steps, max_drive_delta_deg );

  for ( int n = 1; n <= steps; ++n )
  {
    const Real t = Real(n) / Real(steps);
    const Real k = t*t*t*(10.0f + t*(-15.0f + 6.0f*t));

    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      if ( !targets[i].enabled )
        continue;

      phys::JointAngles q;
      q.q0 = targets[i].start.q0 + (targets[i].end.q0 - targets[i].start.q0) * k;
      q.q1 = targets[i].start.q1 + (targets[i].end.q1 - targets[i].start.q1) * k;
      q.q2 = targets[i].start.q2 + (targets[i].end.q2 - targets[i].start.q2) * k;

      // Actuator-level command on purpose: the first steps may still be slightly outside the soft limits (see the START check above),
      // which RobotDog_Leg::setJointAnglesRad() would refuse. The end pose itself has been checked against the limits.
      RobotDog_Leg* leg = legs[i];
      if ( !leg->motors().setJointAnglesRad( q ) )
        return false;
    }

    // Abort on fault or an offline axis DURING the ramp, not only at arrival.
    for ( RobotDog_Leg* leg : legs )
    {
      if ( !leg->isActive() )
        continue;

      Gim6010* motors3[3] = { &leg->abduction(), &leg->hip(), &leg->knee() };

      for ( Gim6010* motor : motors3 )
      {
        if ( !motor->checkIsAlive( MAX_HEARTBEAT_AGE_MS ) )
          return false;

        if ( motors_snapshot[motor->motorId()].heartbeat.axis_state != (u8)Gim6010_AxisState::CLOSED_LOOP_CONTROL )
          return false;
      }
    }

    HAL_Delay( step_ms );
  }

#if 0
  // The motors moved in parallel, so waiting for them one after another costs no more than the slowest one.
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( leg->isActive() && !leg->motors().waitForTargetAngles() )
    {
      DOG_LOG_ERR( "Stand: %s did not reach the stand pose", LEG_NAMES[i] );
      return false;
    }
  }
#else
  // Simultaneous post-move arrival check (not 12 consecutive blocking waits).
  const float MAX_ANGLE_DIFF_DEG      = 1.5f;
  const float MAX_VELOCITY_ON_FINISH  = 5.0f;

  const u32 MAX_WAIT_TIME_MS = 4000;
  const u32 t0 = HAL_GetTick();

  while ( HAL_GetTick() - t0 < MAX_WAIT_TIME_MS )
  {
    bool reached_all = true;
    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      if ( !targets[i].enabled )
        continue;

      RobotDog_Leg* leg = legs[i];

      // The ramp is over and nothing sends targets any more: this is what delivers an end target
      // that found the TX FIFO full on the last step (and keeps the targets fresh, as the main loop does).
      if ( !leg->motors().keepTargetsAlive() )
        return false;

      phys::JointAngles actual;
      if ( !leg->motors().readJointAnglesRad( actual ) )
        return false;

      const phys::JointAngles& ref = targets[i].end;

      if ( std::fabs(RAD2DEG(actual.q0 - ref.q0)) > MAX_ANGLE_DIFF_DEG
        || std::fabs(RAD2DEG(actual.q1 - ref.q1)) > MAX_ANGLE_DIFF_DEG
        || std::fabs(RAD2DEG(actual.q2 - ref.q2)) > MAX_ANGLE_DIFF_DEG
        )
      {
        reached_all = false;
      }

      Gim6010* motors3[3] = { &leg->abduction(), &leg->hip(), &leg->knee() };

      for ( Gim6010* motor : motors3 )
      {
        if ( !motor->checkIsAlive( MAX_HEARTBEAT_AGE_MS ) )
          return false;

        if ( motors_snapshot[motor->motorId()].heartbeat.axis_state != (u8)Gim6010_AxisState::CLOSED_LOOP_CONTROL )
          return false;

        if ( std::fabs(motor->curVelocityDegPerSec( true )) > MAX_VELOCITY_ON_FINISH )
          reached_all = false;
      }
    }

    if ( reached_all )
      return true;

    HAL_Delay( 10 );
  }

  DOG_LOG_ERR( "Stand: not all legs settled within %u ms", MAX_WAIT_TIME_MS );
#endif
  return false;
}
#endif

void RobotDog::disarmAllLegs()
{
  leg_fl.motors().disarm();
  leg_fr.motors().disarm();
  leg_rl.motors().disarm();
  leg_rr.motors().disarm();
}

double RobotDog::dtSum() const // in seconds
{
  return dt_sum_s;
}

// The controller's OWN time base: the sum of every dt it has been stepped with.
//
// It used to be dogTimeSeconds(), which on PC reads a single GLOBAL SimClock.
// That tied the gait phase to a clock nobody in this class owns, with two consequences that only matter for RL:
//   - an episode reset could not rewind the phase, so every episode started somewhere else in the step cycle for reasons invisible to the learner;
//   - several robots could not be stepped independently, which rules out parallel environments - the single biggest lever on how long a training run takes.
// 
// Accumulating dt is also strictly better on stm32: monotonic, no wraparound, no shared state.
double RobotDog::myGlobalTime() const // in seconds
{
  //return dogTimeSeconds();
  return dt_sum_s;
}

void RobotDog::reset( double start_time_s )
{
  is_stopped = false;
  is_faulted = false;
  fault_landing.active = false;
  dt_sum_s   = start_time_s;
  last_error[0] = '\0';
  last_error_what[0] = '\0';
  last_error_leg[0]  = '\0';
  lie_down_reason[0]  = '\0';
  hold_only_reason[0] = '\0';

  transition.active = false;
  transition.pending = false;
  transition.resettle = false;
  resettle.phase = FootResettle::Phase::IDLE;
  gait_blend_active = false;
  stride_fade.valid  = false;

  gait_command = GaitCommand();
  gait.reset();

  clearJointOffsets();

  // An episode starts without the feed-forward; it fades in again if the mode wants it.
  gravity_ff_level    = 0.0f;
  gravity_ff_reported = false;
  for ( RobotDog_Leg* leg : legs )
    leg->setSupportForceN( 0.0f );

#if defined(DOG_PLATFORM_STM32)
  disarm_confirmed = false;
#endif

  if ( moving_mode == RobotMovingMode::SIMPLE_JUMPING )
  {
    // Otherwise startSimpleJump() refuses ("a jump is already active") and the old jump goes on - with phase start times
    // that belong to the previous clock.
    simple_jump_controller.abortSimpleJump();
    initSimpleJump();
  }
}

void RobotDog::setJointOffsetsRad( Real const* offsets_rad, int joints_count )
{
  DOG_ASSERT( joints_count == JOINTS_COUNT );

  if ( !offsets_rad )
  {
    for ( int i = 0; i < JOINTS_COUNT; ++i )
      joint_offsets_rad[i] = 0.0f;

    has_joint_offsets = false;
    return;
  }

  for ( int i = 0; i < JOINTS_COUNT; ++i )
    joint_offsets_rad[i] = offsets_rad[i];

  has_joint_offsets = true;
}

void RobotDog::setGaitType( DogGaitType type )
{
  double time = myGlobalTime();
  gait.setGaitTypeSmooth( type, time );
}

void RobotDog::setGaitTypeHard( DogGaitType type )
{
  gait.reset( type );
}

void RobotDog::setGaitParams( GaitParams const& params )
{
  double time = myGlobalTime();
  gait.setParamsSmooth( params, time );
}

// Inverse kinematics, then the residual correction, then a clamp to the joint limits.
//
// The clamp is not optional:
// setJointAnglesRad() asserts on an out-of-limits pose and, in a release build, returns false - which the caller below turns into disarm + is_faulted.
// A policy that once asks for 0.001 rad past a limit would permanently kill the robot mid-episode.
bool RobotDog::moveFootWithOffsets( RobotDog_Leg& leg, Vector3 const& target_local_pos_m, int leg_index )
{
  if ( !leg.isActive() )
    return true;

  phys::JointAngles q;
  if ( !leg.calcJointAnglesForReachableFootTarget( target_local_pos_m, q ) )
    return false;

  Real const* off = joint_offsets_rad + leg_index * JOINTS_IN_ONE_LEG;

  q.q0 += off[0];
  q.q1 += off[1];
  q.q2 += off[2];

  leg.kinematics().clampToLimits( q );

  return leg.setJointAnglesRad( q );
}

// walk-fast is walked only as a burst: the stride fades in over FAST_WALK_FADE_PERIODS, stays full for FAST_WALK_FULL_CYCLES,
// fades out over FAST_WALK_FADE_PERIODS, the feet step to neutral, and the robot stops in HOLD - without a button.
// With its 2.0 s cycle and 10 cm stride: ~1 s of stepping in place, 2 s speeding up, 4 s at 5 cm/s, 2 s slowing down,
// the steps to neutral and the stand - ~11.5 s and ~30 cm in all (the simulator). Choosing it again while it runs does nothing; any other mode
// (or a long press) ends it the usual way, at once.
static const double FAST_WALK_FADE_PERIODS = 1.0;
static const int    FAST_WALK_FULL_CYCLES  = 2;

static bool   isBurstGait          ( DogGaitType t ) { return t == DogGaitType::WALK_FAST; }

bool RobotDog::updateController( Real dt )
{
  if ( is_stopped )
  {
    if ( fault_landing.active )
      updateFaultLanding( dt ); // the body is still coming down; ends with the disarm
    else
      serviceFault();           // keeps repeating IDLE until every drive confirms it

    return false;
  }

  if ( !std::isfinite( dt ) || dt <= 0.0f )
  {
    DOG_LOG_ERR( "RobotDog::updateController(): invalid dt %0.7f", dt );
    return fail( "invalid dt", "-" );
  }

#ifdef DOG_PLATFORM_STM32
  // Even HOLD must detect a drive that went IDLE, rebooted, faulted or stopped publishing.
  // Do this before feed-forward, mode transitions and any new position commands.
  takeAllMotorsSnapshot();
  const u32 health_now = HAL_GetTick();
  for ( RobotDog_Leg* leg : legs )
    if ( !leg->motors().checkRuntimeHealth( health_now ) )
      return fail( "runtime drive health", leg->name() );

  // Same snapshot. Warning only: a drive that stays far from its target (a blocked joint, a drive at its current limit).
  for ( RobotDog_Leg* leg : legs )
    leg->motors().monitorTracking( health_now, leg->name() );
#endif

  dt_sum_s += static_cast<double>(dt);
  double time = myGlobalTime();

  // Before the mode runs, so the targets it sends in this tick already carry the current load.
  updateGravityFeedForward( dt, time );

  GaitCommand const& cmd = gait_command;

  if ( transition.active )
  {
    if ( !updateModeTransition( time ) )
      return false; // fail() has been called
  }
  else
  switch ( moving_mode )
  {
  case RobotMovingMode::HOLD:
    break;
  case RobotMovingMode::GOAL_POINTS:
    leg_fl.processGoalPoints(); // only one leg moving
    break;
  case RobotMovingMode::SIMPLE_JUMPING:
    if ( !simple_jump_controller.updateSimpleJump( time ) )
      return fail( "jump controller", "-" );
    break;
  case RobotMovingMode::SLOW_SQUAT:
    if ( !slow_squat_controller.update( time ) )
      return fail( "slow squat", "-" );
    break;
  case RobotMovingMode::STRAIGHT_LEGS:
    if ( !straight_legs_controller.update( time ) )
      return fail( "straight legs", "-" );

    // Asked for another mode: the knees are back at the stand pose - from here the switch goes on as from any other mode.
    if ( transition.pending && straight_legs_controller.isAtStand() )
      startModeTransition( time );
    break;
  case RobotMovingMode::LEG_CALIBRATION:
    if ( !leg_calibration_controller.update( time ) )
      return fail( "leg calibration", "-" );

    // Over (done, stopped, or it found something wrong - it has said what): every foot is at the stand pose.
    if ( leg_calibration_controller.isFinished() )
    {
      if ( transition.pending )
        startModeTransition( time );
      else
      {
        moving_mode = RobotMovingMode::HOLD;
        DOG_LOG( "RobotDog: mode %s (the leg calibration is over)", modeName( moving_mode ) );
      }
    }
    break;
  case RobotMovingMode::ZERO_CALIBRATION:
    if ( !zero_calibration_controller.update( time ) )
      return fail( "zero calibration", "-" );

    // Over (done or stopped): every leg is back at the stand pose.
    if ( zero_calibration_controller.isFinished() )
    {
      if ( transition.pending )
        startModeTransition( time );
      else
      {
        moving_mode = RobotMovingMode::HOLD;
        DOG_LOG( "RobotDog: mode %s (the zero calibration is over)", modeName( moving_mode ) );
      }
    }
    break;
  case RobotMovingMode::PHASE_BASED_PARAMETRIC:
    {
    Vector3 p[LEGS_COUNT];
    for ( int i = 0; i < LEGS_COUNT; ++i )
      p[i] = gait.getFootTarget( static_cast<DogLegId>( i ), time, cmd );

    correctStrideFade( p, time );

    Vector3& p_fl = p[ static_cast<int>( DogLegId::FrontLeft  ) ];
    Vector3& p_fr = p[ static_cast<int>( DogLegId::FrontRight ) ];
    Vector3& p_rl = p[ static_cast<int>( DogLegId::RearLeft   ) ];
    Vector3& p_rr = p[ static_cast<int>( DogLegId::RearRight  ) ];

    // After a runtime switch: from the stand pose into the gait, smoothly (see requestMovingMode()).
    const Real blend = gaitBlendIn( time );
    if ( blend >= 1.0f )
      gait_blend_active = false;
    else
    {
      Vector3 const& stand = config.startup_stand_foot_m;
      p_fl = stand + ( p_fl - stand ) * blend;
      p_fr = stand + ( p_fr - stand ) * blend;
      p_rl = stand + ( p_rl - stand ) * blend;
      p_rr = stand + ( p_rr - stand ) * blend;
    }

    // Never a straight knee in a gait (RobotDogConfig::gait_min_knee_bend_deg): a target the leg can reach only straight, or not at
    // all, is pulled toward the hip until the knee keeps its bend (keepKneeBent(): a fraction of a millimetre short of where the
    // straight leg would end). Without it such a target ends - via the reachable IK below - exactly on the straight-knee dead point, and
    // the drives are asked to whip the knee out of it at lift-off. walk-fast (20 cm stride, 2026-11-20) in the simulator: each knee
    // straight 10-12 % of the time and up to 1800 deg/s asked of the drives; with 5 deg ahead / 12 deg behind the hip: never
    // straighter than that, up to 560 deg/s; the same centre-of-mass margin (-0.4 mm), the knees the same, the hips +0.5 N*m.
    // 5 deg everywhere was not enough on the robot (2026-11-21): behind the hip the load straightens the knee (keepKneeBent()).
    if ( config.gait_min_knee_bend_deg > REAL_ZERO || config.gait_min_knee_bend_back_deg > REAL_ZERO )
    {
      const Real front = DEG2RAD( config.gait_min_knee_bend_deg ), back = DEG2RAD( config.gait_min_knee_bend_back_deg );
      const Real soft  = DEG2RAD( config.gait_knee_bend_soft_deg );
      for ( int i = 0; i < LEGS_COUNT; ++i )
        p[i] = legs[i]->kinematics().keepKneeBent( p[i], front, back, soft );
    }

    bool commands_ok = true;

    if ( !has_joint_offsets )
    {
      // Reachable variant: a gait target beyond the leg's reach stretches the leg instead of disarming the robot.
      if ( !leg_fl.moveFootToReachable( p_fl ) ) commands_ok = false;
      if ( !leg_fr.moveFootToReachable( p_fr ) ) commands_ok = false;
      if ( !leg_rl.moveFootToReachable( p_rl ) ) commands_ok = false;
      if ( !leg_rr.moveFootToReachable( p_rr ) ) commands_ok = false;
    } else
    {
      if ( !moveFootWithOffsets( leg_fl, p_fl, 0 ) ) commands_ok = false;
      if ( !moveFootWithOffsets( leg_fr, p_fr, 1 ) ) commands_ok = false;
      if ( !moveFootWithOffsets( leg_rl, p_rl, 2 ) ) commands_ok = false;
      if ( !moveFootWithOffsets( leg_rr, p_rr, 3 ) ) commands_ok = false;
    }

    if ( !commands_ok )
      return fail( "gait command failed", "-" );
    }
    break;
  }

  // A burst gait (walk-fast) has walked its cycles: the same stop as a request for HOLD.
  if ( gait_auto_stop_s > 0.0 && time >= gait_auto_stop_s && moving_mode == RobotMovingMode::PHASE_BASED_PARAMETRIC
    && !transition.pending && !transition.active )
  {
    DOG_LOG( "RobotDog: %s - %d full cycles done, slowing down to Hold", GaitGenerator::gaitTypeName( gaitType() ), FAST_WALK_FULL_CYCLES );
    transition.target      = RobotMovingMode::HOLD;
    transition.set_gait    = false;
    transition.target_gait = DogGaitType::CUSTOM;
    beginGaitStop( time );
  }

  // Leaving the gait: it runs on (stride fading out) until the moment to go to the stand.
  if ( transition.pending && !transition.active && moving_mode == RobotMovingMode::PHASE_BASED_PARAMETRIC )
    updateGaitStop( time );

#if defined(DOG_PLATFORM_STM32)
  if ( moving_mode == RobotMovingMode::SLOW_SQUAT )
    sampleSquatCurrents();

  // A hold still needs fresh setpoints when axis watchdogs are enabled.
  // Identical frames are rate-limited to one per 100 ms (MIN_DELAY_BETWEEN_IDENTICAL_SET_ANGLES_MS in gim6010.cpp).
  // The same call delivers a target that found the TX FIFO full earlier; it fails only after MAX_COMMAND_TX_GAP_MS without a frame.
  if ( !leg_fl.motors().keepTargetsAlive()
    || !leg_fr.motors().keepTargetsAlive()
    || !leg_rl.motors().keepTargetsAlive()
    || !leg_rr.motors().keepTargetsAlive() )
  {
    return fail( "keepalive failed", "-" );
  }
#endif

  // Steps the simulated motors; a NO-OP on stm32 - the real motors run by themselves.
  leg_fl.update( dt );
  leg_fr.update( dt );
  leg_rl.update( dt );
  leg_rr.update( dt );

  return true;
}

enum class JumpProfile
{
  SMALL_JUMP,
  AVERAGE_JUMP,
  AVERAGE2_JUMP,
  BIG_JUMP
};

// ------------------------------------------------------------------------------------------------- gravity feed-forward
//
// Without it every standing joint holds the weight on its position loop alone, i.e. through a position ERROR:
// with the joint stiffness of 8 * pos_gain * vel_gain = 41 N*m/rad the robot stood ~10 mm low and squatted 12-15 mm deeper than asked.
// Here the weight is split between the legs on the ground; each leg turns its share into the actuator torques for its commanded pose
// (tau = -J^T F, see LegKinematics::footForceToJointTorques()) and the drives receive them as the torque feed-forward of the position target.
//
// Open loop on purpose: computed from the COMMANDED poses and the gait plan - no force sensing, no feedback,
// so it cannot destabilize anything; at worst it is an offset the position loops correct.
//
// HOLD and SLOW_SQUAT: all four legs carry. The gait: only the legs in stance, each fading in after touchdown and out before lift-off.
// The jump and the goal points are dynamic or one-legged: there it fades out.
//
// With the robot in the air the same torques simply stretch the legs a little (about 1 cm at the feet, up to 2 cm in a deep squat). Expected.

// Vertical support forces, N, that hold the weight W with the centre of mass at (xc, yc), everything in the body frame, metres:
//
//     sum F = W,    sum F*x = W*xc,    sum F*y = W*yc
//
// With four feet down there are infinitely many solutions; this takes the one with the smallest sum F_i^2 / w_i, where w_i in [0, 1]
// says how much leg i is allowed to carry: F = D A^T (A D A^T + R)^-1 b, D = diag(w). A leg with w = 0 gets exactly nothing,
// a leg fading in or out gets a smoothly changing share, and the others take over the rest - in BALANCE, not in equal parts:
// with the front-left foot in the air and the CoM in the middle, the CoM lies on the FR-RL diagonal and the rear-right leg carries nothing.
//
// R makes the MOMENT balance soft (the total stays exact). It matters only when the support degenerates: at the instant one foot lands
// as another lifts (WALK1: rear-right touches down exactly when front-right lifts off) the remaining feet cannot hold the CoM, and the
// exact balance kept the full load on a leg whose w was already 0.001 - then dropped it to zero in a single 2 ms tick, a 65 N step.
// With R the share of a fading leg goes to zero together with its w, and the moment it cannot carry is left to the position loops.
// SOFT_MOMENT_M2 is in the units of sum w*x^2: well below the ~0.1 m^2 a real support has, so a proper stance is barely touched
// (2-3 N off the exact answer), and well above what a vanishing leg contributes.
//
// A trot stands on one diagonal and switches to the other at a single instant: there the load moves in one tick by design - as it does
// on the real robot at touchdown. A CoM outside the support gives negative forces: they are clipped and the rest is scaled back to W.
static void distributeWeight( Real weight_n, Real xc, Real yc, Vector3 const feet_m[LEGS_COUNT], Real const w[LEGS_COUNT], Real out_f[LEGS_COUNT] )
{
  static const double SOFT_MOMENT_M2 = 0.003;

  for ( int i = 0; i < LEGS_COUNT; ++i )
    out_f[i] = 0.0f;

  // M = A D A^T (symmetric 3x3), rows of A: [1 ...], [x - xc ...], [y - yc ...] - measured from the CoM, so b = (W, 0, 0)
  double m00 = 0, m01 = 0, m02 = 0, m11 = 0, m12 = 0, m22 = 0;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    const double wi = w[i], x = feet_m[i].x - xc, y = feet_m[i].y - yc;
    m00 += wi;      m01 += wi * x;      m02 += wi * y;
                    m11 += wi * x * x;  m12 += wi * x * y;
                                        m22 += wi * y * y;
  }

  if ( m00 <= 1e-6 || weight_n <= 0.0f )
    return; // nobody on the ground, or nothing to carry

  m00 += 1e-6 * m00;
  m11 += SOFT_MOMENT_M2;
  m22 += SOFT_MOMENT_M2;

  const double b0 = weight_n, b1 = 0.0, b2 = 0.0;

  // Cramer's rule on the symmetric 3x3
  const double c00 = m11 * m22 - m12 * m12;
  const double c01 = m02 * m12 - m01 * m22;
  const double c02 = m01 * m12 - m02 * m11;
  const double det = m00 * c00 + m01 * c01 + m02 * c02;
  if ( std::fabs( det ) < 1e-18 )
    return;

  const double c11 = m00 * m22 - m02 * m02;
  const double c12 = m01 * m02 - m00 * m12;
  const double c22 = m00 * m11 - m01 * m01;

  const double l0 = ( c00 * b0 + c01 * b1 + c02 * b2 ) / det;
  const double l1 = ( c01 * b0 + c11 * b1 + c12 * b2 ) / det;
  const double l2 = ( c02 * b0 + c12 * b1 + c22 * b2 ) / det;

  double sum = 0.0;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    double f = w[i] * ( l0 + l1 * ( feet_m[i].x - xc ) + l2 * ( feet_m[i].y - yc ) );
    if ( f < 0.0 )
      f = 0.0;
    out_f[i] = (Real)f;
    sum += f;
  }

  if ( sum > 1e-6 )
    for ( int i = 0; i < LEGS_COUNT; ++i )
      out_f[i] = (Real)( out_f[i] * ( weight_n / sum ) );
}

static Real smoothStep01( Real t )
{
  if ( t <= 0.0f ) return 0.0f;
  if ( t >= 1.0f ) return 1.0f;
  return t * t * ( 3.0f - 2.0f * t );
}

Real RobotDog::legSupportWeight( DogLegId leg_id, double time ) const
{
  // On the way to the stand: from whatever the leg carried when the move began (a foot that had just landed - almost nothing)
  // to its full share, together with the move. Jumping straight to 1 would hand a just-landed foot - or, after a stop that timed out,
  // a foot still in the air - a full share of the weight in one tick.
  if ( transition.active )
  {
    // In the stand, the feet put down once more: the leg in hand gives its share away before it lifts and takes it back after.
    if ( resettle.phase != FootResettle::Phase::IDLE )
      return resettle.weight[ static_cast<int>( leg_id ) ];

    const Real w0 = transition.start_weight[ static_cast<int>( leg_id ) ];
    return w0 + ( 1.0f - w0 ) * transitionProgress( time );
  }

  if ( moving_mode == RobotMovingMode::LEG_CALIBRATION )
    return leg_calibration_controller.supportWeight( static_cast<int>( leg_id ) );

  if ( moving_mode != RobotMovingMode::PHASE_BASED_PARAMETRIC )
    return 1.0f;

  GaitPhaseInfo const info = gait.legPhaseInfo( leg_id, time );

  // While the gait is still being blended in from the stand (after a runtime switch), the "swinging" feet are still mostly on the ground:
  // they keep most of their share, and give it away as the blend goes on.
  const Real blend = gaitBlendIn( time );

  if ( info.is_swing )
    return 1.0f - blend;

  const Real r = config.gravity_ff_stance_ramp;
  if ( r <= 1e-3f )
    return 1.0f;

  // In after touchdown, out before lift-off, so the swing starts and ends (practically) unloaded.
  // The floor keeps a foot that IS on the ground from ever counting as absent: in a trot the old diagonal lifts off at the very tick
  // the new one lands, and with both ramps at zero nobody at all would carry the robot for that tick.
  // With the soft moment balance in distributeWeight() a leg at the floor weight carries only a few newtons.
  static const Real STANCE_MIN_WEIGHT = 1e-3f;

  const Real in  = smoothStep01( info.local_phase / r );
  const Real out = smoothStep01( ( 1.0f - info.local_phase ) / r );
  const Real w   = std::max( STANCE_MIN_WEIGHT, std::min( in, out ) );

  return 1.0f + ( w - 1.0f ) * blend;
}

static const Real GRAVITY_M_S2 = 9.81f;

void RobotDog::applyGravityFeedForward( Real level, Real const weights[LEGS_COUNT] )
{
  // Where the feet are relative to the body: the commanded poses (the targets of the previous tick - 2 ms old, close enough),
  // so the split follows the gait's body sway and the squat depth.
  Vector3 feet_m[LEGS_COUNT];

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];

    phys::JointAngles q;
    const Vector3 foot_local = leg->motors().lastCommandedJointAnglesRad( q ) ? leg->kinematics().forward( q ) : config.startup_stand_foot_m;

    feet_m[i] = leg->legOriginBodyMm() / MILLIMETERS_IN_METER + foot_local;
  }

  const Real weight_n = level * config.gravity_ff_scale * config.body_mass_kg * GRAVITY_M_S2;

  Real forces_n[LEGS_COUNT];
  distributeWeight( weight_n, config.com_x_mm / MILLIMETERS_IN_METER, config.com_y_mm / MILLIMETERS_IN_METER, feet_m, weights, forces_n );

  for ( int i = 0; i < LEGS_COUNT; ++i )
    legs[i]->setSupportForceN( forces_n[i] );
}

void RobotDog::updateGravityFeedForward( Real dt, double time )
{
  // STRAIGHT_LEGS: it matters on the way between the stand and the straight leg; on the straight leg itself
  // the same formula gives next to nothing - the load passes through the joints.
  const bool feet_down = moving_mode == RobotMovingMode::HOLD
                      || moving_mode == RobotMovingMode::SLOW_SQUAT
                      || moving_mode == RobotMovingMode::STRAIGHT_LEGS
                      || moving_mode == RobotMovingMode::LEG_CALIBRATION
                      || moving_mode == RobotMovingMode::PHASE_BASED_PARAMETRIC;

  const Real target_level = ( feet_down && config.gravity_ff_scale > 0.0f ) ? 1.0f : 0.0f;

  const Real step = ( config.gravity_ff_ramp_s > 1e-3f ) ? dt / config.gravity_ff_ramp_s : 1.0f;

  if ( gravity_ff_level < target_level )
    gravity_ff_level = std::min( target_level, gravity_ff_level + step );
  else if ( gravity_ff_level > target_level )
    gravity_ff_level = std::max( target_level, gravity_ff_level - step );

  Real weights[LEGS_COUNT];
  for ( int i = 0; i < LEGS_COUNT; ++i )
    weights[i] = legs[i]->isActive() ? legSupportWeight( static_cast<DogLegId>( i ), time ) : 0.0f;

  applyGravityFeedForward( gravity_ff_level, weights );

  if ( gravity_ff_level >= 1.0f && !gravity_ff_reported )
  {
    gravity_ff_reported = true;

    DOG_LOG( "GravityFF: %0.1f kg x %0.2f, CoM (%0.0f, %0.0f) mm, mode %s", config.body_mass_kg, config.gravity_ff_scale, config.com_x_mm, config.com_y_mm, modeName( moving_mode ) );

    for ( RobotDog_Leg* leg : legs )
    {
      LegActuatorTorques const& t = leg->feedForwardTorquesNm();
      DOG_LOG( "GravityFF: %-12s %5.1f N   abduction %+0.2f  hip %+0.2f  knee %+0.2f N*m", leg->name(), leg->supportForceN(), t.t0, t.t1, t.t2 );
    }
  }

  // Report again after the next full fade-in (a mode change that went through zero).
  if ( gravity_ff_level <= 0.0f )
    gravity_ff_reported = false;
}

// ------------------------------------------------------------------------------------------------- soft landing after a fault
//
// A fault used to send all twelve drives to IDLE in the same tick: the legs folded and 22 kg fell from the standing height.
// Most faults leave most of the robot perfectly able to move - a late heartbeat, a refused command, a mode that failed -
// so the legs that still obey first bring the body down, and only then the drives are released:
//
//   PLANT   a foot the gait had in the air comes straight down to the plane of the others (a fraction of a second);
//   LOWER   every foot is pulled up towards the body by the same amount - the body sinks, level;
//   SETTLE  the pose is held while the gravity feed-forward fades out, so nothing is still pushing when the drives let go.
//
// The feet stay where they stand: all of them get the SAME displacement, so none is dragged across the floor.
// How far the body can come down is decided by the leg with the least room - nearly always a front leg whose foot is behind its hip:
// that thigh is already leaning back and has only so far to go to its limit. Moving the body BACKWARD over the planted feet gives that
// room back, so the plan may also shift the body over the planted feet (RobotDogConfig::fault_landing_max_shift_m).
// Lowered straight down, the worst phase of walk-s stops at -260 mm.
// The deep crouch is also where the torque is - the most this robot is ever asked for - so the plan looks at what HOLDING the end
// pose takes: it prefers the shift that is easiest on the drives, stops the descent where that would exceed
// RobotDogConfig::fault_landing_max_load, and brings the body back to the middle sideways: a gait sways it over the standing legs,
// and in the crouch the side it leans to would carry most of the weight.
// With the defaults the feet end 100...140 mm higher than they stood, depending on where the fault caught the step.
//
// A leg that cannot take part - one of its drives is the fault, or its bus takes no frames - is left alone, holding whatever it holds,
// and the others go without it (straight down only: shifting the body would drag its foot). Its corner stays up and the body tilts;
// that is still a shorter fall than from the full height. With no leg able to follow, everything is disarmed at once, as before.
//
// Open loop like the rest: no force sensing, nobody knows when the belly touches. The feet simply keep coming up to the configured height.

static const int    LANDING_PATH_SAMPLES    = 6;      // points checked along every foot's way
static const Real   LANDING_DEPTH_STEP_M    = 0.01f;  // resolution of the plan
static const Real   LANDING_SHIFT_STEP_M    = 0.02f;
static const Real   LANDING_PLANT_SPEED_M_S = 0.10f;  // a lifted foot coming down
static const double LANDING_MIN_PLANT_S     = 0.15;
static const double LANDING_MIN_LOWER_S     = 0.3;
static const Real   LANDING_NO_MOVE_M       = 0.0001f; // a tenth of a millimetre: below this a stage has nothing to do
static const double LANDING_TIMEOUT_S       = 15.0;   // whatever happens, the drives are released by then

// Can the leg put its foot there? seed_q is the pose it comes from; it is replaced by the solution.
static bool landingReach( RobotDog_Leg const& leg, Vector3 const& foot_m, phys::JointAngles& seed_q )
{
  phys::JointAngles q;
  if ( !leg.kinematics().inverse( foot_m, seed_q, q ) )
    return false;

  seed_q = q;
  return true;
}

// ... and every point of the straight way there.
static bool landingReachAlong( RobotDog_Leg const& leg, Vector3 const& from_m, Vector3 const& to_m, phys::JointAngles seed_q )
{
  for ( int k = 1; k <= LANDING_PATH_SAMPLES; ++k )
  {
    const Real s = static_cast<Real>( k ) / LANDING_PATH_SAMPLES;
    if ( !landingReach( leg, from_m + ( to_m - from_m ) * s, seed_q ) )
      return false;
  }

  return true;
}

bool RobotDog::startFaultLanding()
{
  FaultLanding& landing = fault_landing;
  landing.active = false;

  if ( !config.fault_landing_enabled || !init_completed )
    return false;

  const double time = myGlobalTime();

#if defined(DOG_PLATFORM_STM32)
  takeAllMotorsSnapshot();
  const u32 health_now = HAL_GetTick();
#endif

  // Who can still follow.
  int followers = 0;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];

    landing.follows[i]      = false;
    landing.start_weight[i] = leg->isActive() ? legSupportWeight( static_cast<DogLegId>( i ), time ) : 0.0f;
    landing.cur_weight[i]   = landing.start_weight[i];

    if ( !leg->isActive() )
      continue;

    phys::JointAngles q;
    bool can_follow = leg->motors().lastCommandedJointAnglesRad( q );

#if defined(DOG_PLATFORM_STM32)
    // Quiet: if this leg is the fault, the drive has just been reported.
    if ( can_follow && !leg->motors().checkRuntimeHealth( health_now, true ) )
      can_follow = false;

    // Its bus is not taking frames (very likely that IS the fault): the leg would drop out a few ticks from now anyway,
    // and a plan made with it could shift the body - and drag its feet.
    if ( can_follow && leg->motors().hasUndeliveredTargets() )
      can_follow = false;
#endif

    if ( !can_follow )
    {
      DOG_LOG( "RobotDog: soft landing WITHOUT the %s leg - it is left as it is", leg->name() );
      continue;
    }

    landing.follows[i] = true;
    ++followers;
  }

  if ( followers == 0 )
    return false;

  landing.ff_level           = gravity_ff_level;
  landing.cur_ff_level       = gravity_ff_level;
  landing.first_start_time_s = time;
  landing.replan             = false;

  if ( !planFaultLanding( time ) )
    return false;

  landing.active = true;
  return true;
}

bool RobotDog::planFaultLanding( double time )
{
  FaultLanding& landing = fault_landing;

  // 1. From where: the poses the followers are commanded to right now.
  phys::JointAngles q_start[LEGS_COUNT];
  int  followers  = 0;
  bool all_follow = true;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( landing.follows[i] && !legs[i]->motors().lastCommandedJointAnglesRad( q_start[i] ) )
      landing.follows[i] = false;

    if ( landing.follows[i] )
    {
      landing.start_foot_m[i] = legs[i]->kinematics().forward( q_start[i] );
      ++followers;
    }
    else if ( legs[i]->isActive() )
      all_follow = false;
  }

  if ( followers == 0 )
    return false;

  // 2. The ground plane, in the leg frames: the lowest of the commanded feet stands on it.
  Real z_plane = 0.0f;
  bool have_plane = false;
  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( landing.follows[i] && ( !have_plane || landing.start_foot_m[i].z < z_plane ) )
    {
      z_plane    = landing.start_foot_m[i].z;
      have_plane = true;
    }

  // A foot above it comes straight down. One that cannot (does not happen to a foot the gait has lifted) stays where it is
  // and only takes part in the lowering.
  phys::JointAngles q_plant[LEGS_COUNT];
  Real plant_dist_m = 0.0f;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !landing.follows[i] )
      continue;

    Vector3 planted = landing.start_foot_m[i];
    planted.z = z_plane;

    q_plant[i] = q_start[i];

    if ( landingReachAlong( *legs[i], landing.start_foot_m[i], planted, q_start[i] ) && landingReach( *legs[i], planted, q_plant[i] ) )
    {
      landing.plant_foot_m[i] = planted;
      plant_dist_m = std::max( plant_dist_m, landing.start_foot_m[i].z - z_plane );
    }
    else
    {
      landing.plant_foot_m[i] = landing.start_foot_m[i];
      q_plant[i]              = q_start[i];
    }
  }

  // 3. How far up the feet can come, all together, and with what shift of the body.
  const Real dz_full   = std::max( static_cast<Real>( 0.0f ), config.fault_landing_foot_z_m - z_plane );
  const Real max_shift = all_follow ? std::max( static_cast<Real>( 0.0f ), config.fault_landing_max_shift_m ) : static_cast<Real>( 0.0f );

  // Where the legs that do not follow stand (they still hold their corners), for the weight split below.
  Vector3 idle_foot_m[LEGS_COUNT];
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    phys::JointAngles q;
    idle_foot_m[i] = legs[i]->motors().lastCommandedJointAnglesRad( q ) ? legs[i]->kinematics().forward( q ) : config.startup_stand_foot_m;
  }

  // Can every follower make this move, end point and (with_path) the whole way? out_q_end: their poses at the end.
  auto canMove = [&]( Vector3 const& move, bool with_path, phys::JointAngles out_q_end[LEGS_COUNT] ) -> bool
  {
    for ( int i = 0; i < LEGS_COUNT; ++i )
      if ( landing.follows[i] )
      {
        out_q_end[i] = q_plant[i];
        if ( !landingReach( *legs[i], landing.plant_foot_m[i] + move, out_q_end[i] ) )
          return false;
      }

    if ( with_path )
      for ( int i = 0; i < LEGS_COUNT; ++i )
        if ( landing.follows[i] && !landingReachAlong( *legs[i], landing.plant_foot_m[i], landing.plant_foot_m[i] + move, q_plant[i] ) )
          return false;

    return true;
  };

  // What holding the robot at the end of this move asks of the drives: the worst joint of the worst leg, as a fraction of its
  // max_torque_nm. The full weight, split the way the feed-forward will split it there.
  // The crouch is where the torque is - and a shifted body adds to it: a foot ahead of its hip is a longer lever for the knee.
  auto holdingLoad = [&]( Vector3 const& move, phys::JointAngles const q_end[LEGS_COUNT] ) -> Real
  {
    Vector3 feet_m [LEGS_COUNT];
    Real    weights[LEGS_COUNT];
    Real    forces [LEGS_COUNT];

    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      const Vector3 foot = landing.follows[i] ? landing.plant_foot_m[i] + move : idle_foot_m[i];

      feet_m [i] = legs[i]->legOriginBodyMm() / MILLIMETERS_IN_METER + foot;
      weights[i] = landing.follows[i] ? static_cast<Real>( 1.0f ) : landing.start_weight[i];
    }

    distributeWeight( config.body_mass_kg * GRAVITY_M_S2, config.com_x_mm / MILLIMETERS_IN_METER, config.com_y_mm / MILLIMETERS_IN_METER, feet_m, weights, forces );

    Real worst = 0.0f;
    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      if ( !landing.follows[i] )
        continue;

      Real tau_q[3];
      legs[i]->kinematics().footForceToJointTorques( q_end[i], Vector3( 0.0f, 0.0f, forces[i] ), tau_q );
      const LegActuatorTorques t = LegTransmission::jointToActuatorTorques( tau_q[0], tau_q[1], tau_q[2] );

      worst = std::max( worst, static_cast<Real>( std::fabs( t.t0 ) / config.actuators.abduction.max_torque_nm ) );
      worst = std::max( worst, static_cast<Real>( std::fabs( t.t1 ) / config.actuators.hip      .max_torque_nm ) );
      worst = std::max( worst, static_cast<Real>( std::fabs( t.t2 ) / config.actuators.knee     .max_torque_nm ) );
    }

    return worst;
  };

  // Shifts along the body to try: 0, +step, -step, +2 steps, -2 steps ... up to max_shift.
  static const int MAX_SHIFTS_X = 2 * 8 + 1;

  Real shifts_x[MAX_SHIFTS_X];
  int  count_x = 0;

  for ( int n = 0; n < MAX_SHIFTS_X; ++n )
  {
    const Real d = ( n == 0 ) ? static_cast<Real>( 0.0f ) : ( ( n % 2 ) ? 1.0f : -1.0f ) * LANDING_SHIFT_STEP_M * static_cast<Real>( ( n + 1 ) / 2 );
    if ( std::fabs( d ) <= max_shift + 1e-6f )
      shifts_x[ count_x++ ] = d;
  }

  // Sideways there is nothing to search for: the body goes back to the middle. A gait sways it over the standing legs, and coming
  // down still off to one side would leave that side of the robot with most of the weight in the deepest part of the crouch.
  // "The middle" = the feet, on average, straight under their hips. Up to half of max_shift.
  Real centre_dy = 0.0f;
  if ( max_shift > 0.0f )
  {
    Real sum_y = 0.0f;
    for ( int i = 0; i < LEGS_COUNT; ++i )
      if ( landing.follows[i] )
        sum_y += landing.plant_foot_m[i].y - config.startup_stand_foot_m.y;

    centre_dy = -sum_y / static_cast<Real>( followers );
    centre_dy = std::max( -0.5f * max_shift, std::min( 0.5f * max_shift, centre_dy ) );
  }

  // A bigger shift only if it really is easier on the drives: each step of it must buy 1% of their limit.
  static const Real SHIFT_PENALTY_PER_STEP = 0.01f;

  // The load limit applies only while all legs follow: with a leg missing the estimate means little, and a drive that saturates
  // on the way down still brakes the fall - which beats letting go higher up.
  const bool limit_load = all_follow && config.fault_landing_max_load > 0.0f;

  Real best_dx   = 0.0f;
  Real best_dy   = 0.0f;
  Real best_dz   = 0.0f;
  Real best_load = 0.0f;

  phys::JointAngles q_end[LEGS_COUNT];

  // The depth, from the deepest: at each level the shift along the body that is easiest on the drives - among those every leg
  // can make - and the first level where that is within what the drives may be asked to hold wins
  // (RobotDogConfig::fault_landing_max_load). Depth and shift have to be chosen TOGETHER: the shift that gets a front leg all the way
  // down puts a rear foot far ahead of its hip - a long lever for that knee - while a little higher up a smaller shift does.
  auto searchDepth = [&]( Real dy ) -> bool
  {
    for ( Real dz = dz_full; dz > LANDING_NO_MOVE_M; dz -= LANDING_DEPTH_STEP_M )
    {
      Real loads [MAX_SHIFTS_X];
      Real scores[MAX_SHIFTS_X];
      bool tried [MAX_SHIFTS_X];

      for ( int kx = 0; kx < count_x; ++kx )
      {
        const Vector3 move( shifts_x[kx], dy, dz );

        tried[kx] = !canMove( move, false, q_end );             // cannot even stand there: not a candidate
        if ( tried[kx] )
          continue;

        loads [kx] = holdingLoad( move, q_end );
        scores[kx] = loads[kx] + SHIFT_PENALTY_PER_STEP * static_cast<Real>( std::fabs( shifts_x[kx] ) ) / LANDING_SHIFT_STEP_M;
      }

      for ( ;; )
      {
        int pick = -1;
        for ( int kx = 0; kx < count_x; ++kx )
          if ( !tried[kx] && ( pick < 0 || scores[kx] < scores[pick] ) )
            pick = kx;

        if ( pick < 0 )
          break;

        tried[pick] = true;

        if ( limit_load && loads[pick] > config.fault_landing_max_load )
          continue;                                             // too heavy at this depth with this shift

        if ( canMove( Vector3( shifts_x[pick], dy, dz ), true, q_end ) )
        {
          best_dx   = shifts_x[pick];
          best_dy   = dy;
          best_dz   = dz;
          best_load = loads[pick];
          return true;
        }
      }
    }

    return false;
  };

  // With the body brought to the middle; if that does not work at any depth (it does) - without.
  if ( !searchDepth( centre_dy ) && centre_dy != 0.0f )
    searchDepth( 0.0f );

  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( landing.follows[i] )
      landing.end_foot_m[i] = landing.plant_foot_m[i] + Vector3( best_dx, best_dy, best_dz );

  // 4. The clock. Any foot that is above the plane at all gets a proper plant stage: skipping it for "only a millimetre"
  //    would be that millimetre in one tick.
  const Real speed      = ( config.fault_landing_speed_m_s > 1e-3f ) ? config.fault_landing_speed_m_s : static_cast<Real>( 0.05f );
  const Real lower_dist = std::max( best_dz, static_cast<Real>( std::sqrt( best_dx * best_dx + best_dy * best_dy ) ) );

  landing.plant_duration_s  = ( plant_dist_m > LANDING_NO_MOVE_M ) ? std::max( LANDING_MIN_PLANT_S, static_cast<double>( plant_dist_m / LANDING_PLANT_SPEED_M_S ) ) : 0.0;
  landing.lower_duration_s  = ( lower_dist   > LANDING_NO_MOVE_M ) ? std::max( LANDING_MIN_LOWER_S, static_cast<double>( lower_dist / speed ) ) : 0.0;
  landing.settle_duration_s = std::max( 0.0, static_cast<double>( config.fault_landing_settle_s ) );
  landing.start_time_s      = time;

  // The feet move by +d in the leg frames, i.e. the body moves by -d over them.
  const Real body_x_mm = ( best_dx == 0.0f ) ? static_cast<Real>( 0.0f ) : -best_dx * 1000.0f;
  const Real body_y_mm = ( best_dy == 0.0f ) ? static_cast<Real>( 0.0f ) : -best_dy * 1000.0f;

  DOG_LOG( "RobotDog: soft landing - %d leg(s): feet from z = %0.0f mm up by %0.0f mm (asked: to %0.0f mm), body x %+0.0f y %+0.0f mm, holding torque at the bottom up to %0.0f%% of the drives' limit; plant %0.2f s, lower %0.2f s, settle %0.2f s",
           followers, z_plane * 1000.0f, best_dz * 1000.0f, config.fault_landing_foot_z_m * 1000.0f, body_x_mm, body_y_mm, best_load * 100.0f,
           landing.plant_duration_s, landing.lower_duration_s, landing.settle_duration_s );

  return true;
}

void RobotDog::dropLandingLeg( int leg_index, char const* why )
{
  FaultLanding& landing = fault_landing;

  if ( !landing.follows[leg_index] )
    return;

  // The others carry on, but on a new plan: the old one may be shifting the body, which would now drag this leg's foot.
  landing.follows[leg_index] = false;
  landing.replan             = true;

  DOG_LOG_ERR( "RobotDog: soft landing - the %s leg stops following (%s); it is left as it is", legs[leg_index]->name(), why );
}

void RobotDog::updateFaultLanding( Real dt )
{
  FaultLanding& landing = fault_landing;

  if ( !std::isfinite( dt ) || dt <= 0.0f )
  {
    DOG_LOG_ERR( "RobotDog: soft landing: invalid dt, disarming (dt %0.7f)", dt );
    finishFault();
    return;
  }

  dt_sum_s += static_cast<double>( dt );
  const double time = myGlobalTime();

  if ( time - landing.first_start_time_s > LANDING_TIMEOUT_S )
  {
    DOG_LOG_ERR( "RobotDog: soft landing: not done in %0.0f s, disarming", LANDING_TIMEOUT_S );
    finishFault();
    return;
  }

#if defined(DOG_PLATFORM_STM32)
  // A leg whose drive drops out on the way down is let go; the others carry on.
  takeAllMotorsSnapshot();
  const u32 health_now = HAL_GetTick();
  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( landing.follows[i] && !legs[i]->motors().checkRuntimeHealth( health_now ) )
      dropLandingLeg( i, "drive health" );
#endif

  if ( landing.replan )
  {
    landing.replan = false;

    // From where everything is right now, the load included.
    for ( int i = 0; i < LEGS_COUNT; ++i )
      landing.start_weight[i] = landing.cur_weight[i];
    landing.ff_level = landing.cur_ff_level;

    if ( !planFaultLanding( time ) )
    {
      DOG_LOG_ERR( "RobotDog: soft landing: no leg left for it, disarming" );
      finishFault();
      return;
    }
  }

  const double elapsed = time - landing.start_time_s;
  const double t_plant = landing.plant_duration_s;
  const double t_lower = t_plant + landing.lower_duration_s;
  const double t_end   = t_lower + landing.settle_duration_s;

  if ( elapsed >= t_end )
  {
    DOG_LOG( "RobotDog: soft landing finished - disarming" );
    finishFault();
    return;
  }

  // Where on the way: which stage, and how far through it (0..1, smooth at both ends).
  enum { PLANT, LOWER, SETTLE } stage;
  Real s;

  if ( elapsed < t_plant )
  {
    stage = PLANT;
    s     = smoothStep01( static_cast<Real>( elapsed / landing.plant_duration_s ) );
  }
  else if ( elapsed < t_lower )
  {
    stage = LOWER;
    s     = smoothStep01( static_cast<Real>( ( elapsed - t_plant ) / landing.lower_duration_s ) );
  }
  else
  {
    stage = SETTLE;
    s     = smoothStep01( static_cast<Real>( ( elapsed - t_lower ) / landing.settle_duration_s ) );
  }

  // The load. A foot being planted takes its share as it comes down - like a foot on its way to the stand in a mode switch;
  // from then on every follower stands. A leg that is not following keeps what it had: it is still holding its corner up.
  // At the bottom the whole feed-forward fades out, so the drives let go of a robot that nothing is pushing up any more.
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    const Real w0 = landing.start_weight[i];
    landing.cur_weight[i] = !landing.follows[i]  ? w0
                          : ( stage == PLANT )   ? w0 + ( 1.0f - w0 ) * s
                          :                        static_cast<Real>( 1.0f );
  }

  landing.cur_ff_level = ( stage == SETTLE ) ? landing.ff_level * ( 1.0f - s ) : landing.ff_level;

  applyGravityFeedForward( landing.cur_ff_level, landing.cur_weight );

  // The feet.
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !landing.follows[i] )
      continue;

    RobotDog_Leg* leg = legs[i];

    const Vector3 target = ( stage == PLANT ) ? landing.start_foot_m[i] + ( landing.plant_foot_m[i] - landing.start_foot_m[i] ) * s
                         : ( stage == LOWER ) ? landing.plant_foot_m[i] + ( landing.end_foot_m[i]   - landing.plant_foot_m[i] ) * s
                         :                      landing.end_foot_m[i];

    // Seeded with the last COMMANDED pose, not with the encoders: the plan was made from commanded poses and checked along
    // exactly this path, and a landing must not depend on feedback that may be the very thing that has just failed.
    phys::JointAngles seed;
    phys::JointAngles q;

    if ( !leg->motors().lastCommandedJointAnglesRad( seed ) || !leg->kinematics().inverse( target, seed, q ) )
    {
      dropLandingLeg( i, "target out of reach" );
      continue;
    }

    // In SETTLE the pose no longer changes, but the torque that goes with it does: the same call delivers it.
    if ( !leg->setJointAnglesRad( q ) )
      dropLandingLeg( i, "command not accepted" );
  }

  // Steps the simulated motors; a NO-OP on stm32.
  for ( RobotDog_Leg* leg : legs )
    leg->update( dt );

  // A leg dropped just now: the next tick plans again for the rest - or finds that nobody is left.
}

// ------------------------------------------------------------------------------------------------- runtime mode switch
//
// setMovingMode() only flips the variable, and that is why the buttons "did not work":
//   SLOW_SQUAT and SIMPLE_JUMPING were never started (their controllers stayed idle, the robot just stood),
//   and the gait began from wherever its phase happened to be - every foot jumping to a target 5 cm lower and up to 15 cm away.
// requestMovingMode() does it the way init() does: first the stand pose, then the mode's own start.

static const Real   MODE_SWITCH_FOOT_SPEED_M_S = 0.05f; // the slowest part of the stand-up ramp in init() is about this fast
static const double MODE_SWITCH_MIN_S          = 0.3;
static const double MODE_SWITCH_MAX_S          = 3.0;
static const double GAIT_BLEND_IN_S            = 1.5; // gaits without a four-feet window: blended in over this, from whatever phase

// A switch that does not start from a body standing still in the stand (a gait that has just stopped, the middle of another switch,
// a pose away from the stand) ends with the robot holding the stand this long - exactly as in HOLD - and only then the next mode
// starts: the straight legs, the squat, the calibration, another gait never start from a body still swaying or still on its way.
// From a quiet stand (HOLD -> anything) there is no wait. The rear knee belts that skipped on 2026-11-20 (walk-max -> Straight Legs)
// went before the robot ever reached the stand - in the last steps of the gait - so this alone would not have saved them;
// it only makes sure the target mode always starts the way it starts from HOLD.
static const double MODE_SWITCH_SETTLE_S        = 1.0;
static const Real   MODE_SWITCH_SETTLE_MIN_DIST = 0.005f; // m: a foot this far from the stand pose = not standing in it

// Gaits WITH a four-feet window (duty > 0.75): the cycle is restarted right after a touchdown and the blend-in fits into the window
// that follows, so no foot lifts before the body has shifted - started at a random phase, a foot could lift while the body was still
// in the middle (2.7 mm from the edge of the support triangle in the crawl). The body arrives this much of a period before the next lift-off,
// the same margin the sway hold keeps.
static const double GAIT_START_MARGIN_PERIODS = 0.02;
static const double GAIT_BLEND_IN_MIN_S       = 0.5;  // a shorter window is not used (it would throw the body)

// Walking starts and stops through a stride fade (GaitGenerator::fadeStride()), made slip-free by correctStrideFade().
// In: over this many step periods. Faster is not a matter of slip but of reach: a foot that landed at the neutral point with the stride
// at zero and then rides the whole stance at full speed ends far behind the normal back end of its stride (twice as far at an instant start).
// Out: the feet on the ground slow down and stop where they are, which is always inside the normal stride; then every foot steps
// to its neutral point once. Not zero (a foot in the air would jump with the stride). A quarter of a period was enough for reach,
// but not for the tipping margin of the safe gaits with their 10 cm stride (2026-11-20): stopped at once, the feet stand anywhere
// in the stride, the support triangles of the steps to neutral are skewed, and the worst stop had 33 mm instead of 38.
// Over 1.5 periods every foot lands closer and closer to its neutral point: 38 mm again. The stop takes ~2.5 periods
// (walk-s ~24 s, crawl-s ~32 s); a gait without a stride (the march) stops at the next touchdown as before.
static const double STRIDE_FADE_IN_PERIODS  = 2.0;
static const double STRIDE_FADE_OUT_PERIODS = 1.5;

static double strideFadeInPeriods  ( DogGaitType t ) { return isBurstGait( t ) ? FAST_WALK_FADE_PERIODS : STRIDE_FADE_IN_PERIODS; }
static double strideFadeOutPeriods ( DogGaitType t ) { return isBurstGait( t ) ? FAST_WALK_FADE_PERIODS : STRIDE_FADE_OUT_PERIODS; }


// A stop that finds no moment with all four feet down (a gait with duty <= 0.75 has none) goes to the stand anyway after this.
static const double GAIT_STOP_TIMEOUT_PERIODS = 2.0;

// The feet put down once more after a gait (see FootResettle in robot_dog.h). The order: from one leg to the next the body moves along
// one axis only - 60 mm forward / back or 70 mm sideways - and never across the middle (the march order would cross it diagonally, 92 mm).
// How far the body moves away from a foot: as in the safe gaits and the leg calibration (SAFE_SWAY_*, from the centre of mass) -
// the centre of mass ~45 mm inside the support triangle where the firmware puts it.
// 0.9 + 4 x 1.25 + 3 x 0.9 + 0.9 = 9.5 s. The body moves with the quintic profile: at most 0.5 m/s^2 (70 mm in 0.9 s; walk-fast 0.7).
static const int    RESETTLE_ORDER[LEGS_COUNT] = { 3, 1, 0, 2 }; // RR, FR, FL, RL (DogLegId)
static const double RESETTLE_SHIFT_S  = 0.9;   // the body from one place to the next, all four feet down
static const double RESETTLE_UNLOAD_S = 0.25;  // the feed-forward of the leg about to lift goes to the other three
static const double RESETTLE_LIFT_S   = 0.25;
static const double RESETTLE_AIR_S    = 0.1;   // free of the floor, the foot springs back to where it is commanded
static const double RESETTLE_LOWER_S  = 0.35;  // slowing down: it meets the floor at the end (its corner sank by 1...4 mm)
static const double RESETTLE_LOAD_S   = 0.3;   // ... and takes its share back

bool RobotDog::requestMovingMode( RobotMovingMode mode )
{
  return requestMode( mode, false, DogGaitType::CUSTOM );
}

bool RobotDog::requestGait( DogGaitType type )
{
  return requestMode( RobotMovingMode::PHASE_BASED_PARAMETRIC, true, type );
}

bool RobotDog::requestMode( RobotMovingMode mode, bool set_gait, DogGaitType gait_type )
{
  if ( is_stopped )
  {
    // The reason first: the screen shows only the beginning of an error line.
    DOG_LOG_ERR( "Refused (%s): %s", is_faulted ? "faulted" : "lying down", modeName( mode ) );
    return false;
  }

  if ( hold_only_reason[0] && mode != RobotMovingMode::HOLD )
  {
    DOG_LOG_ERR( "Refused, HOLD only: %s (%s)", modeName( mode ), hold_only_reason );
    return false;
  }

  const double time = myGlobalTime();

  const bool walking   = moving_mode == RobotMovingMode::PHASE_BASED_PARAMETRIC && !transition.active;
  const bool same_gait = mode == RobotMovingMode::PHASE_BASED_PARAMETRIC && ( !set_gait || gait_type == gaitType() );

  if ( walking && same_gait )
  {
    // Already walking with it - or on the way out of it: then it simply goes on, the stride fades back in.
    if ( transition.pending )
    {
      transition.pending = false;

      const Real   stride  = gait.strideScale( time );
      const double fade_s  = strideFadeInPeriods( gaitType() ) * gait.targetParams().period * ( 1.0f - stride );
      gait.fadeStride( 1.0f, time, fade_s, time );

      // A burst goes on as a burst: the full cycles again, then the stop by itself.
      if ( isBurstGait( gaitType() ) )
        gait_auto_stop_s = time + fade_s + FAST_WALK_FULL_CYCLES * gait.targetParams().period;

      DOG_LOG( "RobotDog: stop cancelled - %s goes on", GaitGenerator::gaitTypeName( gaitType() ) );
    }
    return true;
  }

  const bool straight = moving_mode == RobotMovingMode::STRAIGHT_LEGS && !transition.active;

  if ( straight && mode == RobotMovingMode::STRAIGHT_LEGS )
  {
    // Already there - or bending back for another mode: then the legs straighten again from where they are.
    if ( transition.pending )
    {
      if ( !straight_legs_controller.straighten( time ) )
        return false; // it has said why; the knees keep bending back, the switch goes on

      transition.pending = false;
      DOG_LOG( "RobotDog: switch cancelled - back to the straight legs" );
    }
    return true;
  }

  const bool calibrating = moving_mode == RobotMovingMode::LEG_CALIBRATION && !transition.active;

  if ( calibrating && mode == RobotMovingMode::LEG_CALIBRATION )
  {
    if ( transition.pending )
    {
      DOG_LOG_ERR( "Refused: leg calibration still stopping - start it again once it has stopped" );
      return false;
    }
    return true; // already running
  }

  const bool zeroing = moving_mode == RobotMovingMode::ZERO_CALIBRATION && !transition.active;

  if ( zeroing && mode == RobotMovingMode::ZERO_CALIBRATION )
  {
    if ( transition.pending )
    {
      DOG_LOG_ERR( "Refused: zero calibration still stopping - start it again once it has stopped" );
      return false;
    }

    // OK on its own item while it waits: the weights are on.
    zero_calibration_controller.confirmWeights( time );
    return true; // else already running
  }

  // In the stand after a gait, the feet still to be put down once more, or being put down (FootResettle).
  if ( mode == RobotMovingMode::HOLD && isSettlingFeet() )
  {
    // Hold once more on the way into it (a long press, the menu): the robot simply stands. Never with a foot in the air:
    // the one in hand is put down first, then the body comes back to the middle.
    if ( resettle.phase != FootResettle::Phase::IDLE )
    {
      if ( !resettle.stop_requested )
        DOG_LOG( "RobotDog: Hold asked for again - no more feet put down: the one in hand first, then the body to the middle" );
      resettle.stop_requested = true;
    }
    else
    {
      transition.resettle = false;
      DOG_LOG( "RobotDog: Hold asked for again - the feet will not be put down once more" );
    }
    return true;
  }

  const bool resettling = transition.active && resettle.phase != FootResettle::Phase::IDLE;

  transition.target      = mode;
  transition.set_gait    = set_gait;
  transition.target_gait = gait_type;

  if ( resettling )
  {
    // The same as above, then the new mode starts (see updateModeTransition()).
    if ( !resettle.stop_requested )
      DOG_LOG( "RobotDog: %s asked for while the feet are put down once more - the one in hand first, then the body to the middle", modeName( mode ) );
    resettle.stop_requested = true;
    return true;
  }

  if ( calibrating )
  {
    // A foot may be in the air and the body over the other three, or the feet half way through a turn: that is finished first.
    if ( !transition.pending )
    {
      leg_calibration_controller.requestStop();
      transition.pending = true;
      DOG_LOG( "RobotDog: leaving the leg calibration for %s - the step it is in is finished first", modeName( mode ) );
    }
    return true;
  }

  if ( zeroing )
  {
    // In the air, nothing to finish: the legs go straight back to the stand pose, then the switch goes on as from any mode.
    if ( !transition.pending )
    {
      zero_calibration_controller.requestStop();
      transition.pending = true;
      DOG_LOG( "RobotDog: leaving the zero calibration for %s - the legs go back to the stand pose first", modeName( mode ) );
    }
    return true;
  }

  if ( walking )
  {
    if ( !transition.pending )
      beginGaitStop( time );
    // else: already stopping, only the target has changed
    return true;
  }

  if ( straight )
  {
    // Not straight to the stand in foot space, as from the other modes: see the note in straight_legs.h.
    if ( !transition.pending )
    {
      if ( !straight_legs_controller.returnToStand( time ) )
        return false; // it has said why; the robot stays on its straight legs

      transition.pending = true;
      DOG_LOG( "RobotDog: leaving the straight legs for %s - the knees bend back to the stand pose first", modeName( mode ) );
    }
    // else: already bending back, only the target has changed
    return true;
  }

  startModeTransition( time );
  return true;
}

// Stopping a gait = the stride fades out (the feet keep stepping, each one lands at its neutral point),
// then right after a touchdown - the moment the body holds still and all four feet are down (duty > 0.75 and sway_hold) -
// the feet go to the stand pose, which by then is only a sideways shift of the body.
// Cut at a random moment instead, a foot could be in the air with the body leaning away from it, and the move to the stand
// would bring the centre of mass over the empty corner before that foot is down.
void RobotDog::beginGaitStop( double time )
{
  GaitParams const& p = gait.targetParams();

  const Real stride     = gait.strideScale( time );
  const bool has_stride = stride > 1e-3f && ( std::fabs( p.step_length_x ) > 1e-4f || std::fabs( p.step_length_y ) > 1e-4f );

  const double fade_s = has_stride ? strideFadeOutPeriods( p.gait_type ) * p.period * stride : 0.0;
  gait.fadeStride( 0.0f, time, fade_s, time ); // also cancels a fade-in that has not started yet

  transition.pending            = true;
  transition.pending_deadline_s = time + fade_s + GAIT_STOP_TIMEOUT_PERIODS * p.period;
  gait_auto_stop_s              = 0.0; // stopping already

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    transition.leg_settled  [i] = !has_stride;
    transition.leg_was_swing[i] = gait.isLegSwinging( static_cast<DogLegId>( i ), time );
  }

  DOG_LOG( "RobotDog: leaving %s for %s - %s", GaitGenerator::gaitTypeName( p.gait_type ), modeName( transition.target ),
           has_stride ? "the stride fades out first" : "at the next touchdown" );
}

void RobotDog::updateGaitStop( double time )
{
  // A foot that lands with the stride at 10 % or less is within ~5 mm of its neutral point; the move to the stand takes the rest.
  static const Real SETTLED_STRIDE = 0.1f;
  const bool stride_gone = gait.strideScale( time ) <= SETTLED_STRIDE;

  bool any_swing   = false;
  bool touchdown   = false;
  bool all_settled = true;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    const bool swing = legs[i]->isActive() && gait.isLegSwinging( static_cast<DogLegId>( i ), time );

    if ( !swing && transition.leg_was_swing[i] )
    {
      touchdown = true;
      if ( stride_gone )
        transition.leg_settled[i] = true; // landed with (almost) no stride - at its neutral point
    }

    transition.leg_was_swing[i] = swing;

    any_swing   = any_swing   || swing;
    all_settled = all_settled && ( transition.leg_settled[i] || !legs[i]->isActive() );
  }

  if ( touchdown && !any_swing && all_settled )
  {
    startModeTransition( time );
    return;
  }

  if ( time >= transition.pending_deadline_s )
  {
    DOG_LOG( "RobotDog: %s has no moment with all feet down - going to the stand anyway", GaitGenerator::gaitTypeName( gaitType() ) );
    startModeTransition( time );
  }
}

void RobotDog::startModeTransition( double time )
{
  // The weights first: while the gait still runs (or the previous move still goes) they are what the legs carry right now.
  for ( int i = 0; i < LEGS_COUNT; ++i )
    transition.start_weight[i] = legSupportWeight( static_cast<DogLegId>( i ), time );

  // Start (or restart) from wherever the feet are commanded right now - a retarget mid-transition included.
  Real max_dist_m = 0.0f;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !commandedFootPosition( *legs[i], transition.start_foot_m[i] ) )
      transition.start_foot_m[i] = config.startup_stand_foot_m;

    const Vector3 d = config.startup_stand_foot_m - transition.start_foot_m[i];
    max_dist_m = std::max( max_dist_m, (Real)std::sqrt( d * d ) );
  }

  double duration = max_dist_m / MODE_SWITCH_FOOT_SPEED_M_S;
  duration = std::min( MODE_SWITCH_MAX_S, std::max( MODE_SWITCH_MIN_S, duration ) );

  // Before moving_mode is overwritten below: where the robot comes from.
  const bool from_motion = moving_mode != RobotMovingMode::HOLD                       // a gait, the straight legs bent back, the squat...
                        || ( transition.active && transition.settle_s > 0.0 )            // retargeted on the way
                        || max_dist_m > MODE_SWITCH_SETTLE_MIN_DIST;

  transition.settle_s     = ( from_motion && transition.target != RobotMovingMode::HOLD ) ? MODE_SWITCH_SETTLE_S : 0.0;

  // Into HOLD out of a gait (or retargeted to HOLD on the way): in the stand, every foot is put down once more (FootResettle).
  transition.resettle     = config.hold_resettle_lift_m > REAL_ZERO && transition.target == RobotMovingMode::HOLD
                         && ( moving_mode == RobotMovingMode::PHASE_BASED_PARAMETRIC || ( transition.active && transition.resettle ) );
  transition.pending      = false;
  transition.active       = true;
  transition.start_time_s = time;
  transition.duration_s   = duration;

  // The mode that is being left stops right here; the robot holds while the feet travel.
  // The jump controller must be told: left "active", it would refuse the next start ("a jump is already active").
  simple_jump_controller.abortSimpleJump();

  moving_mode       = RobotMovingMode::HOLD;
  gait_blend_active = false;

  DOG_LOG( "RobotDog: switching to %s - feet to the stand pose first (%0.0f mm, %0.1f s)", modeName( transition.target ), max_dist_m * 1000.0f, duration );

  if ( transition.settle_s > 0.0 )
    DOG_LOG( "RobotDog: ... then %0.1f s standing still before %s starts", transition.settle_s, modeName( transition.target ) );

  if ( transition.resettle )
    DOG_LOG( "RobotDog: ... then every foot is put down once more, one by one" );
}

Real RobotDog::transitionProgress( double time ) const
{
  return smoothStep01( (Real)( ( time - transition.start_time_s ) / transition.duration_s ) );
}

bool RobotDog::updateModeTransition( double time )
{
  // In the stand already, the feet being put down once more (FootResettle).
  if ( resettle.phase != FootResettle::Phase::IDLE )
  {
    if ( !updateFootResettle( time ) )
      return fail( "foot re-settle", "-" );

    if ( resettle.phase != FootResettle::Phase::DONE )
      return true;

    // Cut short for another mode: the body has only just stopped - the same wait as after any switch that starts from motion.
    if ( transition.target != RobotMovingMode::HOLD && time < resettle.done_time_s + MODE_SWITCH_SETTLE_S )
      return true;

    resettle.phase    = FootResettle::Phase::IDLE;
    transition.active = false;
    return enterMode( transition.target, time );
  }

  const double s_raw = ( time - transition.start_time_s ) / transition.duration_s;
  const Real   s     = transitionProgress( time );

  Vector3 targets[LEGS_COUNT];
  for ( int i = 0; i < LEGS_COUNT; ++i )
    targets[i] = transition.start_foot_m[i] + ( config.startup_stand_foot_m - transition.start_foot_m[i] ) * s;

  if ( !moveLegsToFootTargets( targets ) )
    return fail( "mode switch to stand", "-" );

  if ( s_raw < 1.0 )
    return true;

  // In the stand: holding it (the targets above stay at the stand pose) for the settle time, if any.
  if ( time < transition.start_time_s + transition.duration_s + transition.settle_s )
    return true;

  // Out of a gait into HOLD: the feet once more, one by one; the switch is over when they are down. If that cannot be done here,
  // the robot simply stays in the stand, as before.
  if ( transition.resettle )
  {
    transition.resettle = false;
    if ( startFootResettle( time ) )
      return true;
  }

  transition.active = false;
  return enterMode( transition.target, time );
}

// ------------------------------------------------------------------------------------------------- the feet put down once more

static Real smootherStep01( Real t ) // quintic: no jump of the acceleration at either end
{
  if ( t <= REAL_ZERO ) return REAL_ZERO;
  if ( t >= REAL_ONE  ) return REAL_ONE;
  return t * t * t * ( t * ( t * Real( 6 ) - Real( 15 ) ) + Real( 10 ) );
}

Vector3 RobotDog::resettleShift( int leg ) const
{
  // Every foot target moves TOWARD the lifted foot, so the body moves away from it; plus the centre of mass offset, as in the gaits
  // (RobotDogConfig::com_x_mm -12: the feet 12 mm back = the body 12 mm further forward for a rear foot, 12 mm less back for a front one).
  Vector3 const& o = legs[leg]->legOriginBodyMm();
  return Vector3( ( o.x >= REAL_ZERO ? SAFE_SWAY_LONGITUDINAL_M : -SAFE_SWAY_LONGITUDINAL_M ) + config.com_x_mm / MILLIMETERS_IN_METER,
                  ( o.y >= REAL_ZERO ? SAFE_SWAY_LATERAL_M      : -SAFE_SWAY_LATERAL_M      ) + config.com_y_mm / MILLIMETERS_IN_METER,
                  REAL_ZERO );
}

void RobotDog::setResettlePhase( FootResettle::Phase phase, double time )
{
  resettle.phase         = phase;
  resettle.phase_start_s = time;
}

void RobotDog::startResettleMove( Vector3 const& to_m, FootResettle::Phase phase, double time )
{
  resettle.shift_from_m = resettle.shift_m;
  resettle.shift_to_m   = to_m;
  setResettlePhase( phase, time );
}

bool RobotDog::startFootResettle( double time )
{
  FootResettle& r = resettle;
  const Real lift_m = config.hold_resettle_lift_m;

  for ( RobotDog_Leg const* leg : legs )
    if ( !leg->isActive() )
    {
      DOG_LOG( "RobotDog: the feet are not put down once more - the %s leg is off", leg->name() );
      return false;
    }

  // Everything the legs will be asked for, checked before anything moves (as the leg calibration does).
  for ( int k = 0; k < LEGS_COUNT; ++k )
  {
    const int     s     = RESETTLE_ORDER[k];
    const Vector3 shift = resettleShift( s );

    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      Vector3 target = config.startup_stand_foot_m + shift;
      if ( i == s )
        target.z += lift_m;

      phys::JointAngles seed = phys::JointAngles::fromDeg( 0.0, 0.0, 0.0 ), q;
      legs[i]->motors().lastCommandedJointAnglesRad( seed );
      if ( !legs[i]->kinematics().inverse( target, seed, q ) )
      {
        DOG_LOG( "RobotDog: the feet are not put down once more - %s cannot reach (%0.1f, %0.1f, %0.1f) mm while %s is lifted",
                 legs[i]->name(), target.x * MILLIMETERS_IN_METER, target.y * MILLIMETERS_IN_METER, target.z * MILLIMETERS_IN_METER, legs[s]->name() );
        return false;
      }
    }
  }

  for ( Real& w : r.weight )
    w = REAL_ONE;

  r.leg_k          = 0;
  r.swing          = -1;
  r.swing_dz_m     = REAL_ZERO;
  r.stop_requested = false;
  r.shift_m        = Vector3( REAL_ZERO, REAL_ZERO, REAL_ZERO );

  startResettleMove( resettleShift( RESETTLE_ORDER[0] ), FootResettle::Phase::SHIFT, time );

  const double total_s = ( LEGS_COUNT + 1 ) * RESETTLE_SHIFT_S
                       + LEGS_COUNT * ( RESETTLE_UNLOAD_S + RESETTLE_LIFT_S + RESETTLE_AIR_S + RESETTLE_LOWER_S + RESETTLE_LOAD_S );

  DOG_LOG( "RobotDog: in the stand - every foot is put down once more, one by one (RR, FR, FL, RL; up by %0.0f mm), %0.1f s",
           lift_m * MILLIMETERS_IN_METER, total_s );
  return true;
}

bool RobotDog::updateFootResettle( double time )
{
  FootResettle& r = resettle;
  const double t = time - r.phase_start_s;
  const Real lift_m = config.hold_resettle_lift_m;

  switch ( r.phase )
  {
  case FootResettle::Phase::SHIFT:
  case FootResettle::Phase::CENTRE:
    r.shift_m = r.shift_from_m + ( r.shift_to_m - r.shift_from_m ) * smootherStep01( (Real)( t / RESETTLE_SHIFT_S ) );

    if ( t < RESETTLE_SHIFT_S )
      break;

    r.shift_m = r.shift_to_m;

    if ( r.phase == FootResettle::Phase::CENTRE )
    {
      r.done_time_s = time;
      setResettlePhase( FootResettle::Phase::DONE, time );
      DOG_LOG( "RobotDog: the feet are down again (%d of %d put down once more)", r.leg_k, LEGS_COUNT );
      break;
    }

    // Over three feet now. Cut short meanwhile: nothing has been lifted yet - straight back to the middle.
    if ( r.stop_requested )
    {
      startResettleMove( Vector3( REAL_ZERO, REAL_ZERO, REAL_ZERO ), FootResettle::Phase::CENTRE, time );
      break;
    }

    r.swing = RESETTLE_ORDER[ r.leg_k ];
    setResettlePhase( FootResettle::Phase::UNLOAD, time );
    break;

  case FootResettle::Phase::UNLOAD:
    r.weight[r.swing] = REAL_ONE - smoothStep01( (Real)( t / RESETTLE_UNLOAD_S ) );
    if ( t >= RESETTLE_UNLOAD_S )
      setResettlePhase( FootResettle::Phase::LIFT, time );
    break;

  case FootResettle::Phase::LIFT:
    r.swing_dz_m = lift_m * smoothStep01( (Real)( t / RESETTLE_LIFT_S ) );
    if ( t >= RESETTLE_LIFT_S )
      setResettlePhase( FootResettle::Phase::AIR, time );
    break;

  case FootResettle::Phase::AIR:
    if ( t >= RESETTLE_AIR_S )
      setResettlePhase( FootResettle::Phase::LOWER, time );
    break;

  case FootResettle::Phase::LOWER:
    r.swing_dz_m = lift_m * ( REAL_ONE - smoothStep01( (Real)( t / RESETTLE_LOWER_S ) ) );
    if ( t >= RESETTLE_LOWER_S )
      setResettlePhase( FootResettle::Phase::LOAD, time );
    break;

  case FootResettle::Phase::LOAD:
    r.weight[r.swing] = smoothStep01( (Real)( t / RESETTLE_LOAD_S ) );
    if ( t < RESETTLE_LOAD_S )
      break;

    r.swing = -1;
    ++r.leg_k;

    if ( r.leg_k < LEGS_COUNT && !r.stop_requested )
      startResettleMove( resettleShift( RESETTLE_ORDER[ r.leg_k ] ), FootResettle::Phase::SHIFT, time );
    else
      startResettleMove( Vector3( REAL_ZERO, REAL_ZERO, REAL_ZERO ), FootResettle::Phase::CENTRE, time );
    break;

  case FootResettle::Phase::IDLE:
  case FootResettle::Phase::DONE:
    break;
  }

  Vector3 targets[LEGS_COUNT];
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    targets[i] = config.startup_stand_foot_m + r.shift_m;
    if ( i == r.swing )
      targets[i].z += r.swing_dz_m;
  }

  return moveLegsToFootTargets( targets );
}

// A mode that refuses to start (the jump checks every phase is reachable BEFORE it moves anything) is not a fault:
// the robot is standing perfectly well, so it stays in HOLD and the operator sees the error. Disarming here would drop it.
bool RobotDog::enterMode( RobotMovingMode mode, double time )
{
  moving_mode = mode;

  bool started = true;

  switch ( mode )
  {
  case RobotMovingMode::SLOW_SQUAT:
    started = initSlowSquat();
    break;

  case RobotMovingMode::STRAIGHT_LEGS:
    started = initStraightLegs();
    break;

  case RobotMovingMode::LEG_CALIBRATION:
    started = initLegCalibration();
    break;

  case RobotMovingMode::ZERO_CALIBRATION:
    started = initZeroCalibration();
    break;

  case RobotMovingMode::SIMPLE_JUMPING:
    started = initSimpleJump();
    break;

  case RobotMovingMode::PHASE_BASED_PARAMETRIC:
    if ( transition.set_gait )
      gait.reset( transition.target_gait );
    else
    {
      // reset() alone would rebuild the params from the preset of their type - and lose params set directly (CUSTOM).
      const GaitParams p = gait.targetParams();
    gait.reset();
      gait.setParamsHard( p );
    }

    // From the stand: first the feet are blended into the gait (stepping in place, the stride held at zero),
    // then the stride fades in - see the note at STRIDE_FADE_PERIODS.
    {
      const double period = gait.targetParams().period;

      Real start_phase = 0.0f;
      const double window_s = GaitGenerator::fourFeetWindow( gait.targetParams(), start_phase ) * period;
      const double blend_s  = window_s - GAIT_START_MARGIN_PERIODS * period;

      if ( blend_s >= GAIT_BLEND_IN_MIN_S )
      {
        gait.restartCycleAt( time, start_phase );
        gait_blend_duration_s = blend_s;
      } else
        gait_blend_duration_s = GAIT_BLEND_IN_S;

    gait_blend_active  = true;
    gait_blend_start_s = time;
      stride_fade.valid  = false;
      gait.fadeStride( 0.0f, time, 0.0, time );
      gait.fadeStride( 1.0f, time + gait_blend_duration_s, strideFadeInPeriods( gaitType() ) * period, time );

      gait_auto_stop_s = isBurstGait( gaitType() )
        ? time + gait_blend_duration_s + ( FAST_WALK_FADE_PERIODS + FAST_WALK_FULL_CYCLES ) * period
        : 0.0;
    }

    DOG_LOG( "RobotDog: gait %s - %0.1f s period, %0.0f mm stride, %0.0f mm lift", GaitGenerator::gaitTypeName( gaitType() ),
             gait.targetParams().period, gait.targetParams().step_length_x * 1000.0f, gait.targetParams().step_height * 1000.0f );

    if ( gait_auto_stop_s > 0.0 )
      DOG_LOG( "RobotDog: a burst - %d full cycles, then it slows down to HOLD by itself (in %0.0f s)", FAST_WALK_FULL_CYCLES, gait_auto_stop_s - time );
    break;

  case RobotMovingMode::HOLD:
  case RobotMovingMode::GOAL_POINTS:
  default:
    break;
  }

  if ( !started )
  {
    DOG_LOG_ERR( "RobotDog: %s could not start - staying in Hold", modeName( mode ) );
    moving_mode = RobotMovingMode::HOLD;
    return true;
  }

  DOG_LOG( "RobotDog: mode %s", modeName( mode ) );
  return true;
}

// The gait's stance is position-based: x = neutral + stride * step * (0.5 - u), u = 0..1 through the stance.
// While the stride scale changes, d/dt of that has a term  d(stride) * step * (0.5 - u)  that is DIFFERENT for every foot on the ground
// (each is at its own u) - the feet would move relative to each other, i.e. slide along the floor: up to 22 mm per stance
// in the crawl with the stride faded over 1.5 periods. That term is cancelled here, per foot, and integrated into an offset;
// all feet on the ground then move together, exactly as the body does. In the air the offset fades out, so the foot lands where the gait wants it.
// Outside a fade the term is zero: a foot keeps the offset it landed with (zero) and nothing changes.
void RobotDog::correctStrideFade( Vector3 targets_m[LEGS_COUNT], double time )
{
  GaitParams const& gp = gait.targetParams();
  const Real scale = gait.strideScale( time );

  if ( !stride_fade.valid )
  {
    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      stride_fade.offset_x [i] = stride_fade.offset_y [i] = 0.0f;
      stride_fade.liftoff_x[i] = stride_fade.liftoff_y[i] = 0.0f;
      stride_fade.was_swing[i] = gait.isLegSwinging( static_cast<DogLegId>( i ), time );
    }
    stride_fade.prev_scale = scale;
    stride_fade.valid      = true;
  }

  const Real d_scale = scale - stride_fade.prev_scale;
  stride_fade.prev_scale = scale;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    GaitPhaseInfo const info = gait.legPhaseInfo( static_cast<DogLegId>( i ), time );

    if ( !info.is_swing )
    {
      if ( stride_fade.was_swing[i] )
        stride_fade.offset_x[i] = stride_fade.offset_y[i] = 0.0f; // touchdown: the swing has already taken it to zero

      const Real k = d_scale * ( 0.5f - info.local_phase );
      stride_fade.offset_x[i] -= k * gp.step_length_x;
      stride_fade.offset_y[i] -= k * gp.step_length_y;
    } else
    {
      if ( !stride_fade.was_swing[i] )
      {
        stride_fade.liftoff_x[i] = stride_fade.offset_x[i];
        stride_fade.liftoff_y[i] = stride_fade.offset_y[i];
      }

      const Real keep = 1.0f - smoothStep01( info.local_phase );
      stride_fade.offset_x[i] = stride_fade.liftoff_x[i] * keep;
      stride_fade.offset_y[i] = stride_fade.liftoff_y[i] * keep;
    }

    stride_fade.was_swing[i] = info.is_swing;

    targets_m[i].x += stride_fade.offset_x[i];
    targets_m[i].y += stride_fade.offset_y[i];
  }
}

Real RobotDog::gaitBlendIn( double time ) const
{
  if ( !gait_blend_active )
    return 1.0f;

  return smoothStep01( (Real)( ( time - gait_blend_start_s ) / gait_blend_duration_s ) );
}

bool RobotDog::commandedFootPosition( RobotDog_Leg& leg, Vector3& out_local_m )
{
  phys::JointAngles q;
  if ( !leg.motors().lastCommandedJointAnglesRad( q ) )
    return false;

  out_local_m = leg.kinematics().forward( q );
  return true;
}

bool RobotDog::moveLegsToFootTargets( Vector3 const targets_m[LEGS_COUNT] )
{
  // Same rule as moveAllActiveLegsTo(): every IK first, so a leg that cannot reach leaves ALL legs where they are.
  phys::JointAngles q[LEGS_COUNT];

  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( legs[i]->isActive() && !legs[i]->calcJointAnglesForFootTarget( targets_m[i], q[i] ) )
      return false;

  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( legs[i]->isActive() && !legs[i]->setJointAnglesRad( q[i] ) )
      return false;

  return true;
}

bool RobotDog::initSimpleJump()
{
  DOG_LOG( "RobotDog::initSimpleJump()" );

  SimpleJumpParams jump;
  jump.stand_pos = config.startup_stand_foot_m;

  JumpProfile jump_profile = JumpProfile::SMALL_JUMP;
  //JumpProfile jump_profile = JumpProfile::AVERAGE_JUMP;
  //JumpProfile jump_profile = JumpProfile::AVERAGE2_JUMP;
  //JumpProfile jump_profile = JumpProfile::BIG_JUMP;

  switch ( jump_profile )
  {
  case JumpProfile::SMALL_JUMP:
    // Tuned on the rig for a -300 mm stand. From the -338 mm stand the push target (-388 mm) lies beyond the straight leg (-358 mm):
    // startSimpleJump() refuses every profile below until they are retuned (see app_config.h).
    // The crouch was cut from 95 to 80 mm for the 60 deg backward limit of the FRONT hips - computed for a thigh of 151 mm.
    // With the real 159 / 139 mm links a crouch from -300 leans the thigh 52 deg at 80 mm and 54 deg at 95 mm.
    jump.crouch     .set(  0.080f, 500 ); // was 0.095f
    jump.push       .set( -0.050f, 405 );
    jump.tuck       .set(  0.070f, 220 );
    jump.before_land.set(  0.020f, 300 );
    jump.land       .set(  0.000f, 100 );
    jump.recover    .set(  0.000f, 100 );
    break;

  case JumpProfile::AVERAGE_JUMP:
    jump.crouch     .set(  0.095f, 500 );
    jump.push       .set( -0.050f, 300 );
    jump.tuck       .set(  0.080f,  80 );
    jump.before_land.set( -0.020f,  80 );
    jump.land       .set(  0.070f, 150 );
    jump.recover    .set(  0.000f, 700 );
    break;

  case JumpProfile::AVERAGE2_JUMP:
    jump.crouch     .set(  0.095f, 500 );
    jump.push       .set( -0.050f, 200 );
    jump.tuck       .set(  0.080f,  80 );
    jump.before_land.set( -0.020f, 110 );
    jump.land       .set(  0.070f, 200 );
    jump.recover    .set(  0.000f, 700 );
    break;

  case JumpProfile::BIG_JUMP:
    jump.crouch     .set(  0.095f, 500 );
    jump.push       .set( -0.050f, 150 );
    jump.tuck       .set(  0.096f, 100 );
    jump.before_land.set( -0.020f, 140 );
    jump.land       .set(  0.070f, 300 );
    jump.recover    .set(  0.000f, 700 );
    break;
  }

  jump.prepare_timeout_ms = 4000;
  jump.arrival_timeout_ms = 1600;
  jump.target_tolerance_m = 0.006f;

  double time = myGlobalTime();

  if ( !simple_jump_controller.startSimpleJump( jump, time ) )
  {
    DOG_LOG_ERR( "startSimpleJump() FAILED" );
    return false;
  }

  return true;
}

// Depth sets the load. With the foot under the hip BOTH the hip and the knee motor carry F * 159 mm * sin(thigh lean),
// and the lean grows as the feet come up. At 54 N per leg (22 kg on four legs), links 159 / 139 mm,
// starting from the -338 mm stand (2.9 N*m per motor already):
//
//   depth    feet at    thigh lean    torque per motor at the bottom
//    40 mm   -298 mm    34.2 deg      4.8 N*m
//    60 mm   -278 mm    39.5 deg      5.5 N*m
//    80 mm   -258 mm    44.2 deg      6.0 N*m
//   110 mm   -228 mm    50.2 deg      6.6 N*m   (the front hips allow 60 deg back)
//
// The current limit of a drive is its run_max_torque_nm (9 N*m, the knees 7.5) divided by its own Kt (LegActuatorsGim::applyLimits()),
// so it does not bind here.
// What does is the CONTINUOUS rating, ~5 N*m (ActuatorConfig::cont_torque_nm): from about 45 mm on, the bottom of every squat is above it
// for a moment. Start shallow, then go deeper.
bool RobotDog::initStraightLegs()
{
  // init() and every mode switch leave the robot standing exactly at the stand pose: the ramp starts there.
  return straight_legs_controller.start( config.startup_stand_foot_m, myGlobalTime() );
}

bool RobotDog::initZeroCalibration()
{
  // From the stand pose, where every mode switch leaves the robot - here with the feet in the air, on the stand.
  ZeroCalibrationParams p;
  p.foot_radius_m = config.foot_radius_mm / 1000.0f;
  return zero_calibration_controller.start( config.startup_stand_foot_m, myGlobalTime(), p );
}

char const* RobotDog::operatorPrompt() const
{
  if ( moving_mode == RobotMovingMode::ZERO_CALIBRATION && !transition.active && zero_calibration_controller.isRunning() )
    return zero_calibration_controller.statusText();
  return "";
}

bool RobotDog::initLegCalibration()
{
  // Like the others it starts from the stand pose, where every mode switch leaves the robot.
  // The shift away from a lifted foot is counted from the centre of mass, as in the safe gaits.
  LegCalibrationParams p;
  p.com_x_m = config.com_x_mm / MILLIMETERS_IN_METER;
  p.com_y_m = config.com_y_mm / MILLIMETERS_IN_METER;
  return leg_calibration_controller.start( config.startup_stand_foot_m, myGlobalTime(), p );
}

bool RobotDog::initSlowSquat()
{
  SlowSquatParams squat;
  squat.stand_pos = config.startup_stand_foot_m; // init() left the robot standing exactly here: the first command does not jump
  squat.depth_m   = 0.040f;
  squat.period_s  = 7.0f;
  squat.cycles    = 20;

  return slow_squat_controller.startSquat( squat, myGlobalTime() );
}

#if defined(DOG_PLATFORM_STM32)
// At the deepest point of every squat the joints carry the most. Ask every drive for its measured Iq there
// (remote frames: 3 per leg, 6 per bus, once per cycle) and log the answers a few milliseconds later.
void RobotDog::sampleSquatCurrents()
{
  const u32 now = HAL_GetTick();

  if ( slow_squat_controller.takeBottomEvent() )
  {
    for ( RobotDog_Leg* leg : legs )
    {
      if ( !leg->isActive() )
        continue;

      leg->abduction().requestIq();
      leg->hip      ().requestIq();
      leg->knee     ().requestIq();
    }

    squat_iq_request_ms = now;
    squat_iq_pending    = true;
    return;
  }

  const u32 ANSWER_WAIT_MS = 20;
  if ( !squat_iq_pending || now - squat_iq_request_ms < ANSWER_WAIT_MS )
    return;

  squat_iq_pending = false;
  takeAllMotorsSnapshot();

  // An answer older than the request is a MISSING answer (printed as nan), not a zero current.
  auto iq = [this]( Gim6010& motor ) -> float
  {
    IqState const& s = motors_snapshot[motor.motorId()].iq;
    const bool fresh = s.last_t != 0 && (u32)( s.last_t - squat_iq_request_ms ) < 0x80000000u;
    return fresh ? s.measured : NAN;
  };

  float a[LEGS_COUNT][3];
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    const bool on = leg->isActive();
    a[i][0] = on ? iq( leg->abduction() ) : NAN;
    a[i][1] = on ? iq( leg->hip()       ) : NAN;
    a[i][2] = on ? iq( leg->knee()      ) : NAN;
  }

  DOG_LOG( "SlowSquat bottom Iq, A (abd hip knee)   %s %+0.1f %+0.1f %+0.1f   %s %+0.1f %+0.1f %+0.1f   %s %+0.1f %+0.1f %+0.1f   %s %+0.1f %+0.1f %+0.1f",
           legs[0]->name(), a[0][0], a[0][1], a[0][2],
           legs[1]->name(), a[1][0], a[1][1], a[1][2],
           legs[2]->name(), a[2][0], a[2][1], a[2][2],
           legs[3]->name(), a[3][0], a[3][1], a[3][2] );
}
#endif
