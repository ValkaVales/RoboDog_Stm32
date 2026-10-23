#pragma once

#include <zygo/math/vector/vec3.h>
#include <array>
#include "dog_consts.h"

using namespace zygo;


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
  GALLOP,

  CUSTOM // params set directly via setParamsHard()/setParamsSmooth()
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
  Real vx       = 0.0f; // m/s, forward
  Real vy       = 0.0f; // m/s, sideways
  Real yaw_rate = 0.0f; // rad/s
};

struct GaitPhaseInfo
{
  bool is_swing;
  Real local_phase; // 0..1 inside stance or swing
};

// All tunables of a single gait. makeGaitParams() returns the built-in presets;
// any field can be tweaked and fed back via setParamsSmooth().
struct GaitParams
{
  DogGaitType gait_type = DogGaitType::CUSTOM;

  Real period      = 3.0f;  // full step period, sec
  Real duty_factor = 0.75f; // fraction of time in stance, for example 0.75 walk, 0.5 trot
  
  Real swing_peak_pos           = 0.75f; // 0.5 = mid-step, 0.65..0.75 = maximum shifted forward
  Real swing_front_arrive_phase = 0.8f;  // when in time the foot has already reached x_front

  Real step_height   = 0.07f; // m
  Real step_length_x = 0.0f;  // m
  Real step_length_y = 0.0f;  // m

  Real body_height    = 0.28f; // m, nominal height of the foot relative to the leg pivot
  Real lateral_offset = 0.0f;  // m, basic lateral foot shift

  Real neutral_x = 0.0f; // m, base point of the foot forward/backward
  Real neutral_y = 0.0f; // m, base point of the foot to the side
  
  Real lateral_sway_amp      = 0.0f; // m, amplitude of the lateral body shift
  Real longitudinal_sway_amp = 0.0f; // m, amplitude of the longitudinal body shift
};


class GaitGenerator
{
private:
  GaitParams params;

  std::array<Real, LEGS_COUNT> phase_addon_on_switch;

  GaitParams transition_from_params;

  std::array<Vector3, LEGS_COUNT> stance_hold_pos;
  mutable std::array<bool, LEGS_COUNT> stance_hold_active;

  double switch_start_time = 0.0;
  double switch_duration   = 0.35;
  bool   switch_active     = false;

public:
  GaitGenerator( DogGaitType type );

  // Built-in presets. Take one, tweak fields, feed back via setParams*().
  static GaitParams makeGaitParams( DogGaitType type );

  // Gait selection by preset
  void setGaitTypeHard  ( DogGaitType type );
  void setGaitTypeSmooth( DogGaitType type, double global_time );

  // Direct parameter control (live tuning of any GaitParams field)
  void setParamsHard  ( GaitParams const& new_params );
  void setParamsSmooth( GaitParams const& new_params, double global_time );

  // Target params (the ones we are transitioning TO)
  GaitParams const& targetParams() const { return params; }

  // Actual blended params at the given moment (equals targetParams() outside transitions)
  GaitParams currentParams( double global_time ) const { return getCurrentGeomParams( global_time ); }

  Vector3 getFootTarget( DogLegId leg_id, double global_time, GaitCommand const& cmd ) const;

private:
  static GaitParams blendGaitParams( GaitParams const& a, GaitParams const& b, Real t );

  GaitParams getCurrentGeomParams( double global_time ) const;
  Real getTransitionBlendK( double global_time ) const;

  static Real getPhaseOffset( DogGaitType gait_type, DogLegId leg_id );
  static Real calcPhase( GaitParams const& p, DogLegId leg_id, double global_time, Real phase_addon );
  static GaitPhaseInfo decodePhase( GaitParams const& p, Real phase );
  static Real encodePhase( GaitParams const& p, GaitPhaseInfo const& info );

  Real getCurrentPhaseAddon( DogLegId leg_id, double global_time ) const;

  //
  static Vector3 getNeutralFootPos( GaitParams const& p, DogLegId leg_id );

  static Vector3 evalStance( GaitParams const& p, DogLegId leg_id, Real local_phase, GaitCommand const& cmd );
  static Vector3 evalSwing ( GaitParams const& p, DogLegId leg_id, Real local_phase, GaitCommand const& cmd );

  static Vector3 evalFootTarget            ( GaitParams const& p, DogLegId leg_id, double global_time, Real phase_addon, GaitCommand const& cmd );
  static Vector3 evalFootTargetByPhaseInfo ( GaitParams const& p, DogLegId leg_id, GaitPhaseInfo const& phase_info, GaitCommand const& cmd );

  Vector3 applyStanceHold( DogLegId leg_id, GaitPhaseInfo const& phase_info, Vector3 const& raw_target, GaitCommand const& cmd ) const;


  // static helper methods
  static Real smooth01( Real t );
  static Real swingXProgress01( Real t, Real arrive_phase );

  static Real skewedBump01( Real t, Real peak_pos );

private:
  Vector3 getBodyShift( double global_time, GaitCommand const& cmd ) const;
  static Real swaySwingWeight( Real local_phase );
};
