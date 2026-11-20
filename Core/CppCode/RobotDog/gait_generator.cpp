#include "gait_generator.h"
#include <cmath>
#include <algorithm>
#include <zygo/core/assert.h>
#include <zygo/math/common/scalar.h>
#include <math.h>


GaitGenerator::GaitGenerator( DogGaitType type )
{
  reset( type );
}

void GaitGenerator::reset()
{
  reset( params.gait_type );
}

void GaitGenerator::reset( DogGaitType type )
{
  params = makeGaitParams( type );
  transition_from_params = params;

  phase_addon_on_switch.fill( 0.0 );
  stance_hold_active.fill( false );

  switch_start_time = 0.0;
  switch_active     = false;

  foot_contact.fill( false );
  probe_z_m.fill( REAL_ZERO );
  probe_latched.fill( false );
  was_swing.fill( false );

  stance_width_command_m = REAL_ZERO;
  stance_width_leg_m .fill( REAL_ZERO );
  stance_width_from_m.fill( REAL_ZERO );
  stance_width_swing .fill( false );
  stance_width_time  .fill( -1.0 );
  stance_start_time.fill( -1.0 );
  touch_z_m.fill( REAL_ZERO );

  stride_from            = REAL_ONE;
  stride_to              = REAL_ONE;
  stride_fade_start_s    = 0.0;
  stride_fade_duration_s = 0.0;

  phase_origin_s = 0.0;
}

// The phase is counted with the TARGET params - exactly as getFootTarget() does it.
// These two used to take the period and the duty factor from the BLENDED params instead. Outside a smooth gait switch that is the same thing;
// during one (setParamsSmooth()) it is not: the blended period moves, t / period jumps, and a foot the trajectory already had in the air
// was still reported as standing - to the gravity feed-forward, to the stride fade and to anything else that asks "is this leg on the ground".
Real GaitGenerator::legPhase01( DogLegId leg_id, double global_time ) const
{
  return calcPhase( params, leg_id, phaseTime( global_time ), getCurrentPhaseAddon( leg_id, global_time ) );
}

bool GaitGenerator::isLegSwinging( DogLegId leg_id, double global_time ) const
{
  return legPhaseInfo( leg_id, global_time ).is_swing;
}

GaitPhaseInfo GaitGenerator::legPhaseInfo( DogLegId leg_id, double global_time ) const
{
  Real const phase = legPhase01( leg_id, global_time );
  return decodePhase( params, phase );
}

char const* GaitGenerator::gaitTypeName( DogGaitType type )
{
  switch ( type )
  {
  case DogGaitType::CRAWL1: return "crawl1";
  case DogGaitType::CRAWL2: return "crawl2";
  case DogGaitType::CRAWL3: return "crawl3";
  case DogGaitType::CRAWL4: return "crawl4";
  case DogGaitType::WALK1:  return "walk1";
  case DogGaitType::WALK2:  return "walk2";
  case DogGaitType::WALK3:  return "walk3";
  case DogGaitType::WALK4:  return "walk4";
  case DogGaitType::TROT:   return "trot";
  case DogGaitType::GALLOP: return "gallop";
  case DogGaitType::MARCH_SAFE: return "march";
  case DogGaitType::CRAWL_SAFE: return "crawl-s";
  case DogGaitType::WALK_SAFE:  return "walk-s";
  case DogGaitType::WALK_MAX:   return "walk-max";
  case DogGaitType::CRAWL_LOW:  return "crawl-low";
  case DogGaitType::WALK_FAST:  return "walk-fast";
  default:                  return "custom";
  }
}

// Fields not mentioned in a preset keep the defaults from the GaitParams declaration.
GaitParams GaitGenerator::makeGaitParams( DogGaitType type )
{
  GaitParams p;

  p.gait_type = type;

  switch ( type )
  {
  case DogGaitType::CRAWL1:
    p.period         = 5.0;
    p.duty_factor    = 0.8;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.9;

    p.step_height     = 0.06;
    p.step_length_x   = 0.25;

    p.body_height     = 0.24;

    p.lateral_sway_amp      = 0.06;
    p.longitudinal_sway_amp = 0.05;

    //p.neutral_x       = -0.050;
    break;
  case DogGaitType::CRAWL2:
    p.period         = 5.0;
    p.duty_factor    = 0.75;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.8;

    p.step_height     = 0.06;
    p.step_length_x   = 0.3;

    p.body_height     = 0.24;

    p.lateral_sway_amp      = 0.06;
    p.longitudinal_sway_amp = 0.05;

    p.neutral_x       = -0.05;
    break;

  case DogGaitType::CRAWL3:
    p.period          = 5.0;
    p.duty_factor     = 0.75;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.99;

    p.step_height     = 0.07;
    p.step_length_x   = 0.32;

    p.body_height = 0.24;// 28;

    p.lateral_sway_amp      = 0.05;
    p.longitudinal_sway_amp = 0.02;
    break;

  case DogGaitType::CRAWL4:
    p.period          = 8.0;
    p.duty_factor     = 0.75;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.99;

    p.step_height     = 0.07;
    p.step_length_x   = 0.44;

    p.body_height = 0.24;// 0.26;// 0.28;

    p.lateral_sway_amp      = 0.05;
    p.longitudinal_sway_amp = 0.02;
    break;

  case DogGaitType::WALK1:
    p.period          = 3.0;
    p.duty_factor     = 0.75;

    p.swing_peak_pos            = 0.75;
    p.swing_front_arrive_phase  = 0.8;

    p.step_height     = 0.07;
    p.step_length_x   = 0.2;//0.22;

    p.body_height     = 0.28;

    p.neutral_x       = 0.02; // ! check

    p.lateral_sway_amp      = 0.05;
    p.longitudinal_sway_amp = 0.02;
    break;

  case DogGaitType::WALK2:
    p.period          = 3.0;
    p.duty_factor     = 0.75;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.8;

    p.step_height     = 0.07;
    p.step_length_x   = 0.24;

    p.body_height     = 0.28;

    p.lateral_sway_amp      = 0.06;
    p.longitudinal_sway_amp = 0.02;
    break;

  case DogGaitType::WALK3:
    p.period          = 4.0;
    p.duty_factor     = 0.75;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.8; // 0.92

    p.step_height     = 0.07;
    p.step_length_x   = 0.23;

    p.body_height     = 0.28;

    p.lateral_sway_amp      = 0.02;
    p.longitudinal_sway_amp = 0.1;
    break;

  case DogGaitType::WALK4:
    p.period          = 4.0;
    p.duty_factor     = 0.75;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.8; // 0.92

    p.step_height     = 0.07;
    p.step_length_x   = 0.22;

    p.body_height     = 0.28;

    p.lateral_sway_amp      = 0.07;
    p.longitudinal_sway_amp = 0.03;
    break;

  case DogGaitType::TROT:
    p.period          = 2.8; // 0.5
    p.duty_factor     = 0.5;

    p.swing_peak_pos           = 0.6;
    p.swing_front_arrive_phase = 0.88;

    p.step_height     = 0.08;
    p.step_length_x   = 0.3;

    p.body_height     = 0.31;
    break;

  case DogGaitType::GALLOP:
    p.period          = 3.8; // 0.35
    p.duty_factor     = 0.5;

    p.swing_peak_pos           = 0.65;
    p.swing_front_arrive_phase = 0.9; // During the first 90% of the swing phase, the foot is carried forward, and during the last 10%, it is mainly lowered down

    p.step_height     = 0.09;
    p.step_length_x   = 0.32;

    p.body_height     = 0.315;
    break;

  // ------------------------------------------------------------------------------------------- the safe ones
  // Chosen in the simulator against the real robot's numbers (22 kg, hip/knee 9 N*m peak and 5 N*m continuous):
  //   - duty 0.9: the swing is short (10 % of the period), between two swings all four feet are down for 15 % of the period;
  //   - sway_hold 1: the body shifts only during those four-feet windows and holds still while a foot is in the air,
  //     the centre of mass then stays inside the support triangle by ~40...45 mm in the march, ~38...41 mm in crawl-s / walk-s, start
  //     and stop included (SAFE_SWAY_LATERAL_M = 35 mm, the body centred on the centre of mass; with it 10 mm behind where the firmware
  //     puts it ~33 mm; the old linear sway: 7...15 mm);
  //   - long periods: the shift has to happen within 15 % of the period - at 6 s that is 0.9 s, body acceleration about 1.3 m/s^2,
  //     at 4 s it is already 6 m/s^2, and a 22 kg body thrown around like that loads the feet far more than the gravity does;
  //     SAFE_SWAY_SLOWDOWN stretches those four-feet windows further (and only them - the swing keeps its time), see dog_consts.h;
  //   - body_height 0.338 = the stand height (RobotDogConfig::startup_stand_foot_m), so the start and the stop move the body only sideways;
  //     one centimetre lower costs 1.2 N*m more on the most loaded hip (three-leg support, gravity feed-forward 6.3 -> 7.5 N*m);
  //   - the stride is limited by the knee at the back end of it: the foot that is about to lift has the body shifted forward over it
  //     as well (away from the lifting rear foot, and the centring on the centre of mass, RobotDogConfig::com_x_mm). With com_x -10 mm,
  //     the smallest knee bend while walking (the simulator, 2026-11-20): stride 0.06 m 28 deg, 0.08 22 deg, 0.10 14 deg (the rear legs,
  //     95 mm behind the hip), 0.12 straight. The front legs have ~10 degrees to spare there: rear_feet_x 10 mm gives the rear ones
  //     the same - 0.10 m with 22 deg everywhere, as the old 0.10 m with the feet under the hips.
  //   - a long stride costs nothing while walking (~41 mm either way), only at a stop: the feet stop wherever they are in their
  //     stride and then step to neutral one by one - with 0.10 m and the quick fade-out the worst stop had 33 mm instead of 38;
  //     STRIDE_FADE_OUT_PERIODS (robot_dog.cpp) of 1.5 brings it back (each foot lands closer and closer to its neutral point).
  case DogGaitType::MARCH_SAFE:
  case DogGaitType::CRAWL_SAFE:
  case DogGaitType::WALK_SAFE:
  case DogGaitType::WALK_MAX:
  case DogGaitType::CRAWL_LOW:
  case DogGaitType::WALK_FAST:
    {
      // At SAFE_SWAY_SLOWDOWN = 1: the period 6 s (the crawls 8 s), duty 0.9 - each swing 10 % of the period, each four-feet window 15 %.
      // The slowdown stretches the windows, where the body shifts, and leaves the swings as they are.
      const Real base_period_s = ( type == DogGaitType::CRAWL_SAFE || type == DogGaitType::CRAWL_LOW ) ? 8.0 : 6.0;
      const Real swing_s       = 0.10 * base_period_s;
      const Real window_s      = 0.15 * base_period_s * SAFE_SWAY_SLOWDOWN;

      p.period      = 4.0 * ( swing_s + window_s );
      p.duty_factor = 1.0 - swing_s / p.period;
    }

    p.swing_peak_pos           = 0.6;
    p.swing_front_arrive_phase = 0.85;

    p.step_height   = 0.04;
    p.step_length_x = 0.0;

    p.body_height = 0.338;

    p.lateral_sway_amp      = SAFE_SWAY_LATERAL_M;
    p.longitudinal_sway_amp = SAFE_SWAY_LONGITUDINAL_M;
    p.sway_hold             = 1.0;

    if ( type == DogGaitType::CRAWL_SAFE || type == DogGaitType::WALK_SAFE )
    {
      // 10 cm a cycle: walk-s 1.04 cm/s (period 9.6 s), crawl-s 0.78 cm/s (12.8 s); at SAFE_SWAY_SLOWDOWN 1 1.7 / 1.25 cm/s.
      // (2026-11-20, was 0.06 / 0.04 m: 0.63 / 0.31 cm/s, and the first 2 periods the stride only fades in - it looked like stepping in place.)
      p.step_length_x = 0.10;
      p.rear_feet_x   = 0.010;
    }

    // ----- the limit tests (2026-11-20): the longest stride, the lowest body - with a hand ready to catch the robot.
    // Searched in the simulator over the body height, stride, rear_feet_x and both sway amplitudes. What sets the limits:
    //   - the abductions (found on the robot, 2026-11-20): the first version swayed 50 / 80 mm sideways to unload the hips -
    //     and an abduction drive gave up within a few steps both times (the ODESC axis error 0x40, the robot lay down):
    //     walk-s with its 35 mm keeps them at 6...8.5 A, 50 mm took them to 11...18 A (18.1 A is the limit, 15 N*m),
    //     80 mm to 15 A at once. The simulator sees only about half of that torque (the vertical load on the sideways lever);
    //     the rest is probably the feet pushing sideways against each other on the floor. So both keep the 35 mm of walk-s;
    //   - reach: the longest stride ends where a knee comes to ~14 deg from straight (1 cm more and the IK clamps it);
    //     the version below stops 1...2 cm short of that (17 / 22 deg);
    //   - drive torque: on three legs the most loaded one carries ~45 % of the weight, and that leg's hip and knee motors both
    //     carry it on the horizontal distance from the hip to the knee - which grows fast as the body comes down:
    //     with the standard sway the peak is 6.7 N*m at the stand, 8.0 at 8 mm lower, 9.2 (the drives' limit) at 18 mm lower.
    //     A bigger sway brings the centre of mass deeper into the support triangle and spreads the weight more evenly over the
    //     three feet: -1.5 N*m at the same height, but every millimetre of it forward/back is a millimetre less reach.
    //     So a crawl much lower than ~2 cm below the stand does not fit these drives at all, whatever the stride - and with the
    //     sideways sway held at 35 mm (the abductions, above) not lower than ~1 cm.
    //   The numbers (simulator, true centre of mass where the firmware puts it / 10 mm behind; on the robot the hips and knees
    //   came out within ~0.5 N*m of the simulator in these gaits, single drives up to ~1.5 above it in walk-s):
    //     walk-max   15 cm, peak hip 7.0, knee 6.4 N*m, abduction as walk-s, centre of mass >= 33 / 28 mm inside the triangle, knee >= 14 deg
    //                (0.335 since 2026-11-20 evening, was 0.334: 7.2 / 6.5 N*m, knee >= 17 deg. 16 cm at 0.335 would leave the knee 5 deg.)
    //                On the robot the rear-left knee came out ~1.25 x the simulator (13.3 A = 8.1 N*m at 0.334) - right at what the belts hold;
    //                crawl-low's 7.5 N*m would be ~9.3 there: its rear knees will lean on the knee limit (RobotDogConfig: 7.5 N*m).
    //     crawl-low  14 cm, peak hip 8.3, knee 7.5 N*m, abduction as walk-s, >= 43 / 38 mm, knee >= 22 deg
    //   (walk-s: 10 cm, 6.5 / 5.9 N*m, 38 mm. The first version: 18 cm at -8 mm and 19 cm at -23 mm - the abductions gave up.)
    if ( type == DogGaitType::WALK_MAX )
    {
      p.body_height           = 0.335;
      p.step_length_x         = 0.15;
      p.rear_feet_x           = 0.020;
      p.lateral_sway_amp      = SAFE_SWAY_LATERAL_M;
      p.longitudinal_sway_amp = SAFE_SWAY_LONGITUDINAL_M;
    }
    else if ( type == DogGaitType::CRAWL_LOW )
    {
      p.body_height           = 0.328;
      p.step_length_x         = 0.14;
      p.rear_feet_x           = 0.020;
      p.lateral_sway_amp      = SAFE_SWAY_LATERAL_M;
      p.longitudinal_sway_amp = 0.045; // more forward/back than walk-s: +8 mm of margin (35 -> 43), a little less on the abductions
    }
    else if ( type == DogGaitType::WALK_FAST )
    {
      // 2026-11-20 evening, second version. 10 cm a cycle of 2.0 s = 5 cm/s, about 5 times walk-s.
      // A lifted foot goes to its new place as fast as is sensible: the swing takes 0.2 s (10 % of the cycle; walk-s 0.6 s,
      // the first walk-fast 0.36), up to 40 mm at the top; the drives are asked for up to ~350 deg/s (hips) / ~470 (knees),
      // their ceiling is 1500. With three feet down only that long, the body sways little: 15 mm sideways, 15 mm forward / back
      // (walk-s 35 / 30), all the time - no waiting on four feet - along a quintic smoothstep from key to key (sway_smooth):
      // sideways 0.7 m/s^2 at most. It speeds up while the leg it leaves is still in the air and slows down while the next one
      // lifts - both push the ground reaction away from the lifted leg, so the real margin is better than the quasi-static one.
      // Simulator, quasi-static: the centre of mass >= 10 mm inside the support triangle (5 with it 10 mm behind where the firmware
      // puts it; walk-s 38); peak hip 6.1, knee 5.6 N*m (on the robot expect up to ~1.3 x on the most loaded rear knee - the knees
      // stop at 7.5 N*m, RobotDogConfig); abduction 1.6; the smallest knee bend 18 deg.
      // The less the sway, the more the two legs of the support diagonal carry: 30 mm -> 15 mm cost +0.5 N*m on the knees, won back
      // by the body 8 mm above the stand (0.346; 0.348 would bring the knee within a few degrees of straight at the end of a stride).
      // Walked only as a burst (RobotDog: speed-up over a cycle, FAST_WALK_FULL_CYCLES at full stride, slow-down over a cycle, HOLD).
      p.period                = 2.0;
      p.duty_factor           = 0.9;
      p.body_height           = 0.346;
      p.step_length_x         = 0.10;
      p.rear_feet_x           = 0.010;
      p.neutral_x             = 0.0;
      p.lateral_sway_amp      = 0.015;
      p.longitudinal_sway_amp = 0.015;
      p.sway_hold             = 0.0;
      p.sway_smooth           = 1.0;
      p.step_height           = 0.04;
    }
    break;

  case DogGaitType::CUSTOM:
    // plain GaitParams defaults
    break;
  }

  return p;
}


GaitParams GaitGenerator::blendGaitParams(
  GaitParams const& a,
  GaitParams const& b,
  Real t
)
{
  to01range( t );

  GaitParams r;

  // Discrete part: the active rhythm/phase pattern is already the new gait.
  r.gait_type = b.gait_type;

  r.period      = lerpNumber( a.period,      b.period,      t );
  r.duty_factor = lerpNumber( a.duty_factor, b.duty_factor, t );

  r.swing_peak_pos           = lerpNumber( a.swing_peak_pos,           b.swing_peak_pos,           t );
  r.swing_front_arrive_phase = lerpNumber( a.swing_front_arrive_phase, b.swing_front_arrive_phase, t );
  r.swing_velocity_match     = lerpNumber( a.swing_velocity_match,     b.swing_velocity_match,     t );

  r.step_height   = lerpNumber( a.step_height,   b.step_height,   t );
  r.step_length_x = lerpNumber( a.step_length_x, b.step_length_x, t );
  r.step_length_y = lerpNumber( a.step_length_y, b.step_length_y, t );

  r.body_height    = lerpNumber( a.body_height,    b.body_height,    t );
  r.lateral_offset = lerpNumber( a.lateral_offset, b.lateral_offset, t );

  r.neutral_x = lerpNumber( a.neutral_x, b.neutral_x, t );
  r.neutral_y = lerpNumber( a.neutral_y, b.neutral_y, t );

  r.rear_feet_x = lerpNumber( a.rear_feet_x, b.rear_feet_x, t );

  r.lateral_sway_amp      = lerpNumber( a.lateral_sway_amp,      b.lateral_sway_amp,      t );
  r.longitudinal_sway_amp = lerpNumber( a.longitudinal_sway_amp, b.longitudinal_sway_amp, t );
  r.sway_hold             = lerpNumber( a.sway_hold,             b.sway_hold,             t );
  r.sway_smooth           = lerpNumber( a.sway_smooth,           b.sway_smooth,           t );

  return r;
}


Real GaitGenerator::getTransitionBlendK( double global_time ) const
{
  if ( !switch_active )
    return REAL_ONE;

  Real t = Real((global_time - switch_start_time) / switch_duration);
  to01range( t );

  return smooth01( t );
}

GaitParams GaitGenerator::getCurrentGeomParams( double global_time ) const
{
  GaitParams p = getBlendedParams( global_time );

  const Real stride = strideScale( global_time );
  p.step_length_x *= stride;
  p.step_length_y *= stride;

  return p;
}

void GaitGenerator::fadeStride( Real to, double start_s, double duration_s, double global_time )
{
  stride_from            = strideScale( global_time );
  stride_to              = to;
  stride_fade_start_s    = start_s;
  stride_fade_duration_s = duration_s > 0.0 ? duration_s : 0.0;
}

Real GaitGenerator::strideScale( double global_time ) const
{
  if ( global_time < stride_fade_start_s )
    return stride_from;

  if ( stride_fade_duration_s <= 0.0 || global_time >= stride_fade_start_s + stride_fade_duration_s )
    return stride_to;

  const Real u = Real( ( global_time - stride_fade_start_s ) / stride_fade_duration_s );
  return lerpNumber( stride_from, stride_to, smooth01( u ) );
}

GaitParams GaitGenerator::getBlendedParams( double global_time ) const
{
  if ( !switch_active )
    return params;

  Real k = getTransitionBlendK( global_time );
  if ( ge( k, REAL_ONE ) )
    return params;

  return blendGaitParams( transition_from_params, params, k );
}

void GaitGenerator::setGaitTypeHard( DogGaitType type )
{
  setParamsHard( makeGaitParams( type ) );
}

void GaitGenerator::setGaitTypeSmooth( DogGaitType type, double global_time )
{
  if ( params.gait_type == type )
    return;

  setParamsSmooth( makeGaitParams( type ), global_time );
}

void GaitGenerator::setParamsHard( GaitParams const& new_params )
{
  params = new_params;
  transition_from_params = params;

  phase_addon_on_switch.fill( REAL_ZERO );
  stance_hold_active.fill( false );

  switch_active = false;
}

void GaitGenerator::setParamsSmooth( GaitParams const& new_params, double global_time )
{
  GaitParams old_phase_params = params;
  GaitParams old_geom_params  = getBlendedParams( global_time ); // the stride fade stays on top of both, it is not part of the switch

  GaitCommand zero_cmd;
  zero_cmd.vx       = REAL_ZERO;
  zero_cmd.vy       = REAL_ZERO;
  zero_cmd.yaw_rate = REAL_ZERO;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    DogLegId leg_id = static_cast<DogLegId>( i );

    Real old_addon = getCurrentPhaseAddon( leg_id, global_time );
    Real old_phase = calcPhase( old_phase_params, leg_id, phaseTime( global_time ), old_addon );

    GaitPhaseInfo old_info = decodePhase( old_phase_params, old_phase );
    Vector3 old_target = evalFootTargetByPhaseInfo( old_geom_params, leg_id, old_info, zero_cmd );

    Real desired_new_phase = encodePhase( new_params, old_info );
    Real canonical_new_phase = calcPhase( new_params, leg_id, phaseTime( global_time ), 0.0 );

    phase_addon_on_switch[i] = fractionalPartSigned( desired_new_phase - canonical_new_phase );

    // If the foot was standing on the ground, do not let the new gait pull it forward along the ground.
    // Keep it locked until the new stance trajectory catches this point from the correct side.
    if ( !old_info.is_swing )
    {
      stance_hold_pos[ i ]    = old_target;
      stance_hold_active[ i ] = true;
    } else
    {
      stance_hold_active[ i ] = false;
    }
  }

  transition_from_params = old_geom_params;
  params = new_params;

  switch_start_time = global_time;
  switch_active     = true;
}

// "Fading": Here, phase_addon gradually fades to zero.
// This means that after the transition, the gait doesn't remain in a "distorted" phasing forever, but smoothly transitions to normal TROT, WALK, GALLOP, and so on.
Real GaitGenerator::getCurrentPhaseAddon( DogLegId leg_id, double global_time ) const
{
  if ( !switch_active )
    return REAL_ZERO;

  Real t = getTransitionBlendK( global_time );

  if ( le( t, REAL_ZERO ) )
    return phase_addon_on_switch[ static_cast<int>( leg_id ) ];

  if ( ge( t, REAL_ONE ) )
    return REAL_ZERO;

  Real k = REAL_ONE - smooth01( t );
  return phase_addon_on_switch[ static_cast<int>( leg_id ) ] * k;
}


Real GaitGenerator::smooth01( Real t )
{
  to01range( t );
  return t * t * (3.0 - 2.0 * t);
}

Real GaitGenerator::swingXProgress01( Real t, Real arrive_phase )
{
  to01range( t );
  toRange( arrive_phase, Real(0.05), REAL_ONE );

  if ( ge( t, arrive_phase ) )
    return REAL_ONE;

  return smooth01( t / arrive_phase );
}

Real GaitGenerator::skewedBump01( Real t, Real peak_pos )
{
  to01range( t );
  toRange( peak_pos, Real(0.05), Real(0.95) );

  if ( t < peak_pos )
  {
    Real u = t / peak_pos;
    return smooth01( u );
  }

  Real u = (t - peak_pos) / (REAL_ONE - peak_pos);
  return REAL_ONE - smooth01( u );
}

Real GaitGenerator::fourFeetWindow( GaitParams const& p, Real& out_start_base_phase )
{
  static const Real EPS = 1e-4f; // just past the touchdown, so the landing leg is not taken for still swinging

  Real best = REAL_ZERO;
  out_start_base_phase = REAL_ZERO;

  for ( int l = 0; l < LEGS_COUNT; ++l )
  {
    const Real start = fractionalPart( REAL_ONE - getPhaseOffset( p.gait_type, static_cast<DogLegId>( l ) ) + EPS ); // leg l at stance start

    Real window = REAL_ONE;
    for ( int m = 0; m < LEGS_COUNT; ++m )
    {
      const Real leg_phase = fractionalPart( start + getPhaseOffset( p.gait_type, static_cast<DogLegId>( m ) ) );
      if ( leg_phase >= p.duty_factor )
      {
        window = REAL_ZERO; // somebody is in the air right there
        break;
      }
      window = std::min( window, p.duty_factor - leg_phase ); // until that leg lifts off
    }

    if ( window > best )
    {
      best = window;
      out_start_base_phase = start;
    }
  }

  return best;
}

Real GaitGenerator::getPhaseOffset( DogGaitType gait_type, DogLegId leg_id )
{
  switch ( gait_type )
  {
  case DogGaitType::TROT:
    switch ( leg_id ) // Diagonal pairs
    {
    case DogLegId::FrontLeft:  return 0.0;
    case DogLegId::RearRight:  return 0.0;
    case DogLegId::FrontRight: return 0.5;
    case DogLegId::RearLeft:   return 0.5;
    }
    break;

  case DogGaitType::CRAWL1:
  case DogGaitType::CRAWL2:
  case DogGaitType::CRAWL3:
  case DogGaitType::CRAWL4:
  case DogGaitType::WALK1:
  case DogGaitType::WALK2:
  case DogGaitType::MARCH_SAFE:
  case DogGaitType::CRAWL_SAFE:
  case DogGaitType::WALK_SAFE:
  case DogGaitType::WALK_MAX:
  case DogGaitType::CRAWL_LOW:
  case DogGaitType::WALK_FAST:
    switch ( leg_id ) // Lateral sequence
    {
    case DogLegId::RearLeft:   return 0.75;
    case DogLegId::FrontLeft:  return 0.50;
    case DogLegId::RearRight:  return 0.25;
    case DogLegId::FrontRight: return 0.00;
    }
    break;

  case DogGaitType::WALK3:
    switch ( leg_id ) // Lateral sequence (TODO: maybe change)
    {
    case DogLegId::RearLeft:   return 0.75;
    case DogLegId::RearRight:  return 0.50;
    case DogLegId::FrontLeft:  return 0.25;
    case DogLegId::FrontRight: return 0.00;
    }
    break;

  case DogGaitType::WALK4:
  case DogGaitType::GALLOP:
  default: // including CUSTOM
    switch ( leg_id )
    {
    case DogLegId::FrontLeft:  return 0.00;
    case DogLegId::RearRight:  return 0.25;
    case DogLegId::FrontRight: return 0.50;
    case DogLegId::RearLeft:   return 0.75;
    }
    break;
  }

  return REAL_ZERO;
}


Real GaitGenerator::calcPhase( GaitParams const& p, DogLegId leg_id, double global_time, Real phase_addon )
{
  Real base_phase = Real(global_time / p.period);
  return fractionalPart( base_phase + getPhaseOffset( p.gait_type, leg_id ) + phase_addon );
}

GaitPhaseInfo GaitGenerator::decodePhase( GaitParams const& p, Real phase )
{
  ZgAssert( p.duty_factor >= 0.01f && p.duty_factor <= 0.99f );

  GaitPhaseInfo info;

  if ( phase < p.duty_factor )
  {
    info.is_swing    = false;
    info.local_phase = phase / p.duty_factor;
  } else
  {
    info.is_swing    = true;
    info.local_phase = (phase - p.duty_factor) / (REAL_ONE - p.duty_factor);
  }

  to01range( info.local_phase );
  return info;
}

Real GaitGenerator::encodePhase( GaitParams const& p, GaitPhaseInfo const& info )
{
  Real t = info.local_phase;
  to01range( t );

  if ( info.is_swing )
    return p.duty_factor + t * (REAL_ONE - p.duty_factor);

  return t * p.duty_factor;
}

Vector3 GaitGenerator::getNeutralFootPos( GaitParams const& p, DogLegId leg_id )
{
  Vector3 res;
  const bool rear = leg_id == DogLegId::RearLeft || leg_id == DogLegId::RearRight;
  res.x = p.neutral_x + ( rear ? p.rear_feet_x : REAL_ZERO );

  Real side = REAL_ZERO;

  switch ( leg_id )
  {
  case DogLegId::FrontLeft:
  case DogLegId::RearLeft:
    side = +REAL_ONE;
    break;

  case DogLegId::FrontRight:
  case DogLegId::RearRight:
    side = -REAL_ONE;
    break;
  }

  res.y = p.neutral_y + side * p.lateral_offset;
  res.z = -p.body_height;
  return res;
}


Vector3 GaitGenerator::evalStance( GaitParams const& p, DogLegId leg_id, Real local_phase, GaitCommand const& cmd )
{
  Vector3 neutral = getNeutralFootPos( p, leg_id );

  Real s = local_phase;

  Real step_x = p.step_length_x;
  Real step_y = p.step_length_y;

  // TODO: bind to cmd.vx/cmd.vy
  Real x_front = neutral.x + REAL_HALF * step_x;
  Real x_back  = neutral.x - REAL_HALF * step_x;

  Real y_outer = neutral.y + REAL_HALF * step_y;
  Real y_inner = neutral.y - REAL_HALF * step_y;

  Vector3 p0( x_front, y_outer, neutral.z );
  Vector3 p1( x_back,  y_inner, neutral.z );

  return Vector3::lerpVectors( p0, p1, s );
}

Vector3 GaitGenerator::evalSwing( GaitParams const& p, DogLegId leg_id, Real local_phase, GaitCommand const& cmd )
{
  Vector3 neutral = getNeutralFootPos( p, leg_id );

  Real t  = local_phase;
  Real sx = swingXProgress01( t, p.swing_front_arrive_phase );

  if ( p.swing_velocity_match > REAL_ZERO )
  {
    // Cubic Hermite from 0 to 1 with both end slopes equal to the stance slope, expressed in units of swing-local phase:
    //     m = v_stance * T_swing / step = -(1 - duty) / duty
    // - independent of step length and period, which is why it needs no extra tuning.
    // The curve starts by going slightly NEGATIVE: right after lift-off the foot keeps moving backwards for a moment, exactly as it was moving on the ground.
    const Real m = -(REAL_ONE - p.duty_factor) / p.duty_factor;

    const Real t2 = t * t;
    const Real t3 = t2 * t;

    const Real hermite = (-2*t3 + 3*t2) + m * (2*t3 - 3*t2 + t);

    sx = lerpNumber( sx, hermite, p.swing_velocity_match );
  }

  Real step_x = p.step_length_x;
  Real step_y = p.step_length_y;

  Real x_back  = neutral.x - REAL_HALF * step_x;
  Real x_front = neutral.x + REAL_HALF * step_x;

  Real y_inner = neutral.y - REAL_HALF * step_y;
  Real y_outer = neutral.y + REAL_HALF * step_y;

  Vector3 p0( x_back,  y_inner, neutral.z );
  Vector3 p1( x_front, y_outer, neutral.z );

  Vector3 res = Vector3::lerpVectors( p0, p1, sx );

  // foot raising
  res.z += p.step_height * skewedBump01( t, p.swing_peak_pos );

  return res;
}

// -------------------------------------------------------------------------------------------------- Shifting the center of body to the left and right
Real GaitGenerator::swaySwingWeight( Real lp )
{
  // 0 at the beginning/end of the swing,
  // ~1 in the middle, with a plateau - so that the body stays above the support for almost the entire swing, and does not "peck" at the joints.
  to01range( lp );

  const Real RAMP     = 0.2;
  const Real INV_RAMP = REAL_ONE - RAMP;

  if ( lp <     RAMP ) return       smooth01(  lp             / RAMP );
  if ( lp > INV_RAMP ) return REAL_ONE - smooth01( (lp - INV_RAMP) / RAMP );

  return REAL_ONE;
}

// Zero velocity AND zero acceleration at both ends; peak speed 1.875, peak acceleration 5.77 (of distance / time, / time^2).
static Real quinticSmoothStep01( Real u )
{
  return u * u * u * ( u * ( u * Real( 6 ) - Real( 15 ) ) + Real( 10 ) );
}

Vector3 GaitGenerator::getBodyShift( double global_time, GaitCommand const& cmd ) const
{
  GaitParams geom = getCurrentGeomParams( global_time );

  // Common base phase of the cycle (as in calcPhase: the same division by period).
  Real base_phase = fractionalPart( phaseTime( global_time ) / params.period );

  struct Key
  {
    Real phase;
    Vector3 shift;
  };
  Key keys[LEGS_COUNT];

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    DogLegId leg = static_cast<DogLegId>( i );

    Real offset = getPhaseOffset( params.gait_type, leg );

    // The center of this leg's swing window in the base phase.
    // Window in the base phase: [duty - offset, 1 - offset], center = (1 + duty) / 2 - offset.
    Real center = fractionalPart((REAL_ONE + params.duty_factor) * REAL_HALF - offset);

    Real side_x = REAL_ZERO;// (leg == DogLegId::FrontLeft || leg == DogLegId::FrontRight) ? +1.0 : -1.0;
    Real side_y = REAL_ZERO;// (leg == DogLegId::FrontRight || leg == DogLegId::RearRight) ? +1.0 : -1.0;

    switch ( leg )
    {
    case DogLegId::FrontLeft:
      side_x = +REAL_ONE;
      side_y = -REAL_ONE;
      break;
    case DogLegId::FrontRight:
      side_x = +REAL_ONE;
      side_y = +REAL_ONE;
      break;
    case DogLegId::RearRight:
      side_x = -REAL_ONE;
      side_y = +REAL_ONE;
      break;
    case DogLegId::RearLeft:
      side_x = -REAL_ONE;
      side_y = -REAL_ONE;
      break;
    }

    // Full target body shift when EXACTLY this leg is in the air.
    keys[i].phase = center;
    keys[i].shift = Vector3(
      -geom.longitudinal_sway_amp * side_x,
      -geom.lateral_sway_amp      * side_y,
      REAL_ZERO
    );
  }

  // Sorting 4 keys by phase
  for ( int a = 0; a < LEGS_COUNT; ++a )
    for ( int b = a + 1; b < LEGS_COUNT; ++b )
      if ( keys[b].phase < keys[a].phase )
      {
        Key tmp = keys[a];
        keys[a] = keys[b];
        keys[b] = tmp;
      }

  // Segment [keys[i0], keys[i0+1]] (in a circle) containing base_phase.
  int i0 = 3; // by default - a "wrapper" segment between the last and the first
  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( base_phase >= keys[i].phase )
      i0 = i;

  int i1 = ( i0 + 1 ) % LEGS_COUNT;

  Real seg = fractionalPart( keys[i1].phase - keys[i0].phase ); // segment length, > 0
  Real rel = fractionalPart( base_phase - keys[i0].phase );

  Real t = ( seg > EPSILON ) ? rel / seg : REAL_ZERO;
  applyMax( t, REAL_ONE );

  // See GaitParams::sway_smooth. The hold below, where there is one, still takes over by its own weight.
  if ( geom.sway_smooth > REAL_ZERO )
    t = lerpNumber( t, quinticSmoothStep01( t ), geom.sway_smooth );

  // Hold the key while its leg is in the air, move on four feet only (see GaitParams::sway_hold).
  // The keys sit at the swing centres, so a swing covers +-(1 - duty) / 2 of the period around each key;
  // the extra margin makes the body arrive a little before lift-off and leave a little after touchdown.
  if ( geom.sway_hold > REAL_ZERO )
  {
    const Real SWAY_HOLD_MARGIN = 0.02f; // of the period
    const Real hold = REAL_HALF * ( REAL_ONE - params.duty_factor ) + SWAY_HOLD_MARGIN;
    const Real move = seg - REAL_TWO * hold;

    if ( move > 0.02f ) // a trot has no four-feet time between swings: keep the straight line there
    {
      Real u = ( rel - hold ) / move;
      to01range( u );

      // Quintic smoothstep: zero velocity AND zero acceleration at both ends, so the body starts and stops the move without a jerk.
      const Real s = quinticSmoothStep01( u );
      t = lerpNumber( t, s, geom.sway_hold );
    }
  }

  return Vector3::lerpVectors( keys[i0].shift, keys[i1].shift, t );
}


// --------------------------------------------------------------------------------------------------
Vector3 GaitGenerator::getFootTarget( DogLegId leg_id, double global_time, GaitCommand const& cmd ) const
{
  GaitParams geom_params = getCurrentGeomParams( global_time );
  Real phase_addon = getCurrentPhaseAddon( leg_id, global_time );
  Real phase = calcPhase( params, leg_id, phaseTime( global_time ), phase_addon );

  GaitPhaseInfo phase_info = decodePhase( params, phase );

  Vector3 raw_target = evalFootTargetByPhaseInfo( geom_params, leg_id, phase_info, cmd );
  Vector3 result = applyStanceHold( leg_id, phase_info, raw_target, cmd );

  // Extra stance width. "Outward" is -y for the left legs and +y for the right ones (the foot-target frame has +y to the right),
  // i.e. the opposite of the sign GaitParams::lateral_offset uses.
  {
    const bool left = ( leg_id == DogLegId::FrontLeft || leg_id == DogLegId::RearLeft );
    result.y += ( left ? -REAL_ONE : REAL_ONE ) * updateStanceWidth( leg_id, phase_info, global_time );
  }

  // The body shift is the same for all legs.
  // The supporting feet are on the ground, so shifting the target in the body frame physically moves the body itself in the desired direction.
  // The sway is counted from the centre of mass: with it 20 mm behind the middle the feet go 20 mm back - the body 20 mm forward over them.
  Vector3 body_shift = getBodyShift( global_time, cmd ) - com_offset_m;
  result.x -= body_shift.x;
  result.y -= body_shift.y;

  result = applySlope( leg_id, result );

  return applyGroundProbe( leg_id, phase_info, global_time, result );
}

Real GaitGenerator::updateStanceWidth( DogLegId leg_id, GaitPhaseInfo const& phase_info, double global_time ) const
{
  const int i = static_cast<int>( leg_id );

  if ( !phase_info.is_swing )
  {
    // On the ground: hold the width the foot landed with, whatever the command is doing.
    stance_width_swing[i] = false;
    stance_width_time [i] = global_time;
    return stance_width_leg_m[i];
  }

  if ( !stance_width_swing[i] )
  {
    stance_width_swing [i] = true;
    stance_width_from_m[i] = stance_width_leg_m[i]; // lift-off
  }

  // Ease from the lift-off width to the command over the swing, so the foot arrives exactly at touchdown...
  Real s = phase_info.local_phase;
  if ( s < REAL_ZERO ) s = REAL_ZERO;
  if ( s > REAL_ONE  ) s = REAL_ONE;
  s = s * s * ( (Real)3 - (Real)2 * s );

  const Real wanted = stance_width_from_m[i] + ( stance_width_command_m - stance_width_from_m[i] ) * s;

  // ...but never faster than the limit. Idempotent within one tick: the same global_time gives dt = 0.
  double dt = ( stance_width_time[i] >= 0.0 ) ? ( global_time - stance_width_time[i] ) : 0.0;
  if ( dt < 0.0 )
    dt = 0.0;

  const Real max_step = stance_width_max_speed_m_s * (Real)dt;
  Real delta = wanted - stance_width_leg_m[i];

  if ( delta >  max_step ) delta =  max_step;
  if ( delta < -max_step ) delta = -max_step;

  stance_width_leg_m[i] += delta;
  stance_width_time [i]  = global_time;

  return stance_width_leg_m[i];
}

Vector3 GaitGenerator::applyStanceHold( DogLegId leg_id, GaitPhaseInfo const& phase_info, Vector3 const& raw_target, GaitCommand const& cmd ) const
{
  int index = static_cast<int>( leg_id );
  if ( !stance_hold_active[ index ] )
    return raw_target;

  // Once the leg has left stance, the hold is no longer needed.
  if ( phase_info.is_swing )
  {
    stance_hold_active[ index ] = false;
    return raw_target;
  }

  Vector3 hold_target = stance_hold_pos[ index ];

  // For forward walking, stance target should move backward in body frame,
  // i.e. x should not increase while the foot is on the ground.
  // If later you implement backward walking, this branch reverses the rule.
  bool is_backward_command = cmd.vx < -1e-6;

  if ( !is_backward_command )
  {
    if ( raw_target.x > hold_target.x )
      return hold_target;
  } else
  {
    if ( raw_target.x < hold_target.x )
      return hold_target;
  }

  // The new stance trajectory has caught the locked point from the correct side.
  // From this moment it may continue normally.
  stance_hold_active[ index ] = false;
  return raw_target;
}

Vector3 GaitGenerator::evalFootTargetByPhaseInfo( GaitParams const& p,  DogLegId leg_id, GaitPhaseInfo const& phase_info, GaitCommand const& cmd )
{
  if ( phase_info.is_swing )
    return evalSwing( p, leg_id, phase_info.local_phase, cmd );

  return evalStance( p, leg_id, phase_info.local_phase, cmd );
}

Vector3 GaitGenerator::evalFootTarget( GaitParams const& p, DogLegId leg_id, double global_time, Real phase_addon, GaitCommand const& cmd )
{
  Real phase = calcPhase( p, leg_id, global_time, phase_addon );
  GaitPhaseInfo info = decodePhase( p, phase );

  return evalFootTargetByPhaseInfo( p, leg_id, info, cmd );
}
