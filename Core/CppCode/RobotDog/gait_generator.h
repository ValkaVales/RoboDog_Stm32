#pragma once

#include "MyMath/vector/vector3f.h"
#include <array>


enum class DogGaitType
{
  CRAWL1,
  CRAWL2,
  CRAWL3,
  CRAWL4,
  WALK1,
  WALK2,
  WALK3,
  WALK4,
  TROT,
  GALLOP
};

enum class DogLegId
{
  FrontLeft   = 0,
  FrontRight  = 1,
  RearLeft    = 2,
  RearRight   = 3
};

struct GaitCommand
{
  float vx       = 0.0f; // m/s, forward
  float vy       = 0.0f; // m/s, sideways
  float yaw_rate = 0.0f; // rad/s
};

struct GaitPhaseInfo
{
  bool is_swing;
  float local_phase; // 0..1 inside stance or swing
};

struct GaitParams
{
  DogGaitType gait_type;

  float period;        // full step period, sec
  float duty_factor;   // fraction of time in stance, for example 0.75 walk, 0.5 trot

  float swing_peak_pos; // 0.5 = mid-step, 0.65..0.75 = maximum shifted forward
  float swing_front_arrive_phase; // when in time the foot had already reached x_front

  float step_height;   // m
  float step_length_x; // m
  float step_length_y; // m

  float body_height;   // m, nominal height of the foot relative to the leg pivot
  float lateral_offset;// m, basic lateral foot shift

  float neutral_x;     // m, base point of the foot forward/backward
  float neutral_y;     // m, base point of the foot to the side

  float lateral_sway_amp;      // m, amplitude of the lateral body shift
  float longitudinal_sway_amp; // м, amplitude of the longitudinal body shift
};


class GaitGenerator
{
private:
  GaitParams params;

  std::array<float, 4> phase_addon_on_switch;

  GaitParams transition_from_params;

  std::array<Vector3f, 4> stance_hold_pos;
  mutable std::array<bool, 4> stance_hold_active;

  float switch_start_time = 0.0;
  float switch_duration   = 0.35;
  bool   switch_active     = false;

public:
  GaitGenerator( DogGaitType type );

  void setGaitTypeHard  ( DogGaitType type );
  void setGaitTypeSmooth( DogGaitType type, float global_time );

  Vector3f getFootTarget( DogLegId leg_id, float global_time, GaitCommand const& cmd ) const;

private:
  static GaitParams makeGaitParams( DogGaitType type );
  static GaitParams blendGaitParams( GaitParams const& a, GaitParams const& b, float t );

  GaitParams getCurrentGeomParams( float global_time ) const;
  float getTransitionBlendK( float global_time ) const;

  static float getPhaseOffset( DogGaitType gait_type, DogLegId leg_id );
  static float calcPhase( GaitParams const& p, DogLegId leg_id, float global_time, float phase_addon );
  static GaitPhaseInfo decodePhase( GaitParams const& p, float phase );
  static float encodePhase( GaitParams const& p, GaitPhaseInfo const& info );

  float getCurrentPhaseAddon( DogLegId leg_id, float global_time ) const;

  //
  static Vector3f getNeutralFootPos( GaitParams const& p, DogLegId leg_id );

  static Vector3f evalStance( GaitParams const& p, DogLegId leg_id, float local_phase, GaitCommand const& cmd );
  static Vector3f evalSwing ( GaitParams const& p, DogLegId leg_id, float local_phase, GaitCommand const& cmd );

  static Vector3f evalFootTarget            ( GaitParams const& p, DogLegId leg_id, float global_time, float phase_addon, GaitCommand const& cmd );
  static Vector3f evalFootTargetByPhaseInfo ( GaitParams const& p, DogLegId leg_id, GaitPhaseInfo const& phase_info, GaitCommand const& cmd );

  Vector3f applyStanceHold( DogLegId leg_id, GaitPhaseInfo const& phase_info, Vector3f const& raw_target, GaitCommand const& cmd ) const;


  // static helper methods
  static float smooth01( float t );
  static float swingXProgress01( float t, float arrive_phase );

  static float parabola01( float t );
  static float skewedBump01( float t, float peak_pos );

private:
  Vector3f getBodyShift( float global_time, GaitCommand const& cmd ) const;
  static float swaySwingWeight( float local_phase );
};

