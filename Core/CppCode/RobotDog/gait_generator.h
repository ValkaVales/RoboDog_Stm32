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
  float vx;       // м/с, вперёд
  float vy;       // м/с, вбок
  float yaw_rate; // рад/с
};

struct GaitPhaseInfo
{
  bool is_swing;
  float local_phase; // 0..1 внутри stance или swing
};

struct GaitParams
{
  DogGaitType gait_type;

  float period;        // полный период шага, сек
  float duty_factor;   // доля времени в stance, например 0.75 walk, 0.5 trot

  float swing_peak_pos; // 0.5 = середина шага, 0.65..0.75 = максимум смещён вперёд
  float swing_front_arrive_phase; // когда по времени стопа уже дошла до x_front

  float step_height;   // м
  float step_length_x; // м
  float step_length_y; // м

  float body_height;   // м, номинальная высота стопы относительно таза
  float lateral_offset;// м, базовое боковое смещение ноги

  float neutral_x;     // м, базовая точка ноги вперёд/назад
  float neutral_y;     // м, базовая точка ноги вбок

  float lateral_sway_amp;      // м, амплитуда бокового перевала корпуса
  float longitudinal_sway_amp; // м, амплитуда продольного перевала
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

  Vector3f getFootTarget(
    DogLegId leg_id,
    float global_time,
    GaitCommand const& cmd
  ) const;

private:
  static float wrapSigned01( float x );

  static GaitParams makeGaitParams( DogGaitType type );
  static GaitParams blendGaitParams(
    GaitParams const& a,
    GaitParams const& b,
    float t
  );

  GaitParams getCurrentGeomParams( float global_time ) const;
  float getTransitionBlendK( float global_time ) const;

  static float getPhaseOffset(
    DogGaitType gait_type,
    DogLegId leg_id
  );

  static float calcPhase(
    GaitParams const& p,
    DogLegId leg_id,
    float global_time,
    float phase_addon
  );

  static GaitPhaseInfo decodePhase(
    GaitParams const& p,
    float phase
  );

  static float encodePhase(
    GaitParams const& p,
    GaitPhaseInfo const& info
  );

  float getCurrentPhaseAddon(
    DogLegId leg_id,
    float global_time
  ) const;


  static Vector3f getNeutralFootPos(
    GaitParams const& p,
    DogLegId leg_id
  );// const;

  static Vector3f evalStance(
    GaitParams const& p,
    DogLegId leg_id,
    float local_phase,
    GaitCommand const& cmd
  );// const;

  static Vector3f evalSwing(
    GaitParams const& p,
    DogLegId leg_id,
    float local_phase,
    GaitCommand const& cmd
  );// const;

  static Vector3f evalFootTarget(
    GaitParams const& p,
    DogLegId leg_id,
    float global_time,
    float phase_addon,
    GaitCommand const& cmd
  );// const;

  static Vector3f evalFootTargetByPhaseInfo(
    GaitParams const& geom_params,
    DogLegId leg_id,
    GaitPhaseInfo const& phase_info,
    GaitCommand const& cmd
  );

  Vector3f applyStanceHold(
    DogLegId leg_id,
    GaitPhaseInfo const& phase_info,
    Vector3f const& raw_target,
    GaitCommand const& cmd
  ) const;


  // static helper methods
  static float smooth01( float t );
  static float swingXProgress01( float t, float arrive_phase );

  static float parabola01( float t );
  static float skewedBump01( float t, float peak_pos );
  static Vector3f lerpVector3( Vector3f const& a, Vector3f const& b, float t );

private:
  Vector3f getBodyShift( float global_time, GaitCommand const& cmd ) const;
  static float swaySwingWeight( float local_phase );
};

