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

  // Slow, statically stable gaits for the real 22 kg robot (see makeGaitParams()):
  // duty 0.9 and more - three feet always down, all four between the swings; the body moves only while all four are down (sway_hold),
  // so the centre of mass stays inside the support triangle (see SAFE_SWAY_* in dog_consts.h). Everything about them is slow on purpose.
  MARCH_SAFE, // stepping in place
  CRAWL_SAFE, // forward, ~0.8 cm/s (SAFE_SWAY_SLOWDOWN 2; 1.25 at 1), 10 cm a cycle
  WALK_SAFE,  // forward, ~1.0 cm/s (1.7 at 1), 10 cm a cycle - the fastest of the three

  // The same mechanics pushed to the limits of reach and drive torque - for tests with a hand ready to catch the robot:
  WALK_MAX,   // forward, 15 cm a cycle (~1.6 cm/s), the body 3 mm below the stand
  CRAWL_LOW,  // forward, 14 cm a cycle (~1.1 cm/s), the body 10 mm below the stand - as low as the hips and abductions allow

  // Faster, NOT statically stable all the time: quick swings (0.2 s), the body sways little and never waits on four feet, so the centre
  // of mass stays only a little inside the support triangle - and with a wrong centre of mass or a push, on its edge or outside. Walked as a burst (RobotDog): it speeds up, walks a few cycles,
  // slows down and stops in HOLD by itself.
  WALK_FAST,

  CUSTOM // params set directly via setParamsHard()/setParamsSmooth()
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

  // 0 = the original swing profile,
  // 1 = a profile whose horizontal velocity matches stance at both ends of the swing (cubic Hermite with end slopes -(1-duty)/duty).
  //
  // The reasoning was sound - stance drags the foot back at a constant speed while the original swing parks it at the front,
  // so touchdown has a velocity STEP in the commanded trajectory - but MEASURED IT DOES NOT HELP.
  // Commanded jitter was unchanged (17.16 -> 17.21 rad/s^2) and the tracked result got worse (17.1 -> 20.3 at the accurate solver settings).
  // 
  // The tremble comes from somewhere else. Kept, off by default, so the experiment does not have to be redone.
  Real swing_velocity_match = 0.0f;

  Real step_height   = 0.07f; // m
  Real step_length_x = 0.0f;  // m
  Real step_length_y = 0.0f;  // m

  Real body_height    = 0.28f; // m, nominal height of the foot relative to the leg pivot
  Real lateral_offset = 0.0f;  // m, basic lateral foot shift

  Real neutral_x = 0.0f; // m, base point of the foot forward/backward
  Real neutral_y = 0.0f; // m, base point of the foot to the side

  // m, the rear feet stand this much in front of neutral_x (the front ones stay where they are).
  // What it is for: a long stride on rear legs that are short of reach at the back end of it (see the safe gaits in makeGaitParams()).
  Real rear_feet_x = 0.0f;
  
  Real lateral_sway_amp      = 0.0f; // m, amplitude of the lateral body shift
  Real longitudinal_sway_amp = 0.0f; // m, amplitude of the longitudinal body shift

  // How the body moves between the sway keys (one key per leg, at the middle of its swing, shifted AWAY from that leg).
  //   0 - the original: straight from key to key, all the time. In a lateral-sequence crawl the body then crosses from one side
  //       to the other exactly while the next leg lifts: at lift-off it has done only ~20 % of the way, and the CoM sits 1 cm
  //       from the edge of the support triangle.
  //   1 - hold the key while the leg is in the air (plus a small margin), move only while all four feet are down.
  //       Needs a duty factor well above 0.75, so that there IS time on four feet between the swings.
  Real sway_hold = 0.0f;

  // Without a hold (or where there is no four-feet time to hold in): 0 - the body goes from key to key at a constant speed,
  // starting and stopping with a jump of speed at every key; 1 - the same path in the same time, but with the quintic smoothstep
  // over the whole segment: no jump of speed or acceleration at the keys, the body leaves a key slowly (the lifted leg's key -
  // it stays away from that leg a little longer) and arrives at the next one already slow. Peak acceleration 5.8 * distance / time^2.
  Real sway_smooth = 0.0f;
};


// How the gait reacts to a sloped surface. See applySlope() for the reasoning.
struct SlopeAdaptationParams
{
  bool enabled = true;

  // Fraction of the terrain angle the BODY follows.
  // 1 = parallel to the surface, 0 = horizontal.
  // 
  // Parallel keeps all four legs in the middle of their workspace (on a 15 degree slope a horizontal body needs 16 cm more leg on one end than the other).
  // Less than 1 on the way down keeps the nose from diving onto the front legs, which are already doing the braking.
  Real body_parallel_coeff_up   = 1.0f;
  Real body_parallel_coeff_down = 0.8f;

  // Multiplier on the uphill shift h * tan(alpha).
  // 1 is the EXACT cancellation of how far the centre of mass's gravity projection slides downhill;
  // it is not a tuning constant, but the knob exists so the effect can be switched off and compared.
  Real com_shift_gain = 1.0f;

  // Height of the centre of mass above the plane of the feet, metres.
  // Measured on this robot:
  // CoM at 0.270, feet at 0.028.
  Real com_height_m = 0.24f;

  // Cap on the shift, metres.
  // h * tan(alpha) grows without bound; the leg workspace does not.
  // 
  // At 0.07 m (about 16 degrees on this robot) the rear foot still reaches the back of its stride with the longitudinal sway on top.
  // Beyond that the IK fails and the robot disarms itself, which is a worse outcome than a slightly short shift.
  Real max_shift_m = 0.07f;
};


class GaitGenerator
{
private:
  GaitParams params;

  SlopeAdaptationParams slope;
  Real terrain_pitch = 0.0f; // rad, positive = uphill AHEAD
  Real terrain_roll  = 0.0f; // rad, positive = ground rises to the LEFT (+Y)

  std::array<Vector3, LEGS_COUNT> leg_origins_m; // in the body frame; needed to rotate about the body centre
  bool has_leg_origins = false;

  Vector3 com_offset_m = Vector3( 0.0, 0.0, 0.0 ); // see setComOffset

  // ---------------------------------------------------------------------------------------------------------------- Touchdown handling
  // Contact flags as reported by the foot sensors (noise and all), set once per control step.
  std::array<bool, LEGS_COUNT> foot_contact{ { false, false, false, false } };

  // Ground probing: after the planned swing ends, a foot that has NOT touched anything keeps going down until it does.
  // Without this a descent is unwalkable - the planned touchdown height is the plane under the trunk, the ground ahead is lower,
  // and the foot simply hangs in the air while the body pitches into the hole.
  mutable std::array<Real  , LEGS_COUNT>  probe_z_m         { { 0, 0, 0, 0 } };    // extra downward reach, <= 0
  mutable std::array<bool  , LEGS_COUNT>  probe_latched     { { false, false, false, false } }; // contact seen this stance
  mutable std::array<bool  , LEGS_COUNT>  was_swing         { { false, false, false, false } };

  // ---- extra stance width, commanded from outside (see setStanceWidthOffset)
  Real stance_width_command_m = 0.0f;                                                              // m per side, + wider
  mutable std::array<Real  , LEGS_COUNT>  stance_width_leg_m   { { 0.0f, 0.0f, 0.0f, 0.0f } };      // what each leg has now
  mutable std::array<Real  , LEGS_COUNT>  stance_width_from_m  { { 0.0f, 0.0f, 0.0f, 0.0f } };      // what it stood with at lift-off
  mutable std::array<bool  , LEGS_COUNT>  stance_width_swing   { { false, false, false, false } };
  mutable std::array<double, LEGS_COUNT>  stance_width_time    { { -1.0, -1.0, -1.0, -1.0 } };      // last update, < 0 = none yet
  Real stance_width_max_speed_m_s = 0.3f;
  mutable std::array<double, LEGS_COUNT>  stance_start_time { { -1, -1, -1, -1 } }; // < 0 = no history yet
  mutable std::array<Real  , LEGS_COUNT>  touch_z_m         { { 0, 0, 0, 0 } };       // planned z at the moment of early touchdown

  // Master switch for the touchdown handling below.
  // 
  // OFF by default: it is implemented and runs, but with a PROXIMITY contact signal
  // (foot within 1 cm of the ground, which is what the simulator's flag currently is)
  // it holds the foot exactly where the plan would have pressed it in, and an unloaded foot on an incline loses more than a hanging one gains.
  // 
  // It wants a LOAD-based contact - which is what a real foot switch reports. See the README.
  bool touchdown_enabled = false;

  Real probe_rate_m_s   = 0.25f; // how fast the foot searches downward
  Real probe_max_m      = 0.08f; // how far it may search
  // Once contact is reported the target goes THIS much further down, so the foot actually loads.
  // A contact sensor fires at first touch; a foot held exactly there carries no weight and the robot stands on three legs without knowing it.
  Real probe_press_m    = 0.015f;

  // ----------------------------------------------------------------------------------------------------------------
  std::array<Real, LEGS_COUNT> phase_addon_on_switch;

  GaitParams transition_from_params;

  std::array<Vector3, LEGS_COUNT> stance_hold_pos;
  mutable std::array<bool, LEGS_COUNT> stance_hold_active;

  double switch_start_time = 0.0;
  double switch_duration   = 0.35;
  bool   switch_active     = false;

  // The step cycle is counted from here (see restartCycleAt()); 0 = from global time zero, as it always was.
  double phase_origin_s = 0.0;
  double phaseTime( double global_time ) const { return global_time - phase_origin_s; }

  // Stride fade, see fadeStride(). 1 = the stride of the params as they are.
  Real   stride_from            = 1.0f;
  Real   stride_to              = 1.0f;
  double stride_fade_start_s    = 0.0;
  double stride_fade_duration_s = 0.0;

public:
  GaitGenerator( DogGaitType type );

  // Returns the generator to the state a freshly constructed one would be in, keeping the current gait type.
  // Needed for RL: an episode reset restores the physics world exactly, but stance_hold_*, switch_* and phase_addon_on_switch live HERE
  // and would otherwise survive the reset, making the first steps of a new episode depend on the previous one.
  void reset();
  void reset( DogGaitType type );

  // Phase of one leg in [0,1): 0 = start of stance, duty_factor = the stance->swing boundary.
  // Exposed because a learned policy has to SEE where in the step cycle it is;
  // without it the observation is ambiguous - the same joint angles occur twice per cycle with opposite intent.
  Real legPhase01( DogLegId leg_id, double global_time ) const;
  bool isLegSwinging( DogLegId leg_id, double global_time ) const;

  // Stance or swing, and how far into it (0..1). Used to decide how much of the weight a leg is carrying (gravity feed-forward).
  GaitPhaseInfo legPhaseInfo( DogLegId leg_id, double global_time ) const;

  // ---------------------------------------------------------------------------------------------------------------- Slope adaptation
  // Terrain angles in the body's yaw frame.
  // Whoever estimates them (a plane fit through recent contact points, or the simulator's ground truth) sets them here; the generator only USES them.
  void setTerrainSlope( Real pitch_rad, Real roll_rad ) { terrain_pitch = pitch_rad; terrain_roll = roll_rad; }
  Real terrainPitch() const { return terrain_pitch; }
  Real terrainRoll () const { return terrain_roll;  }

  void setSlopeAdaptation( SlopeAdaptationParams const& p ) { slope = p; }
  SlopeAdaptationParams const& slopeAdaptation() const { return slope; }
  SlopeAdaptationParams      & slopeAdaptation()       { return slope; }

  // Extra stance width, metres PER SIDE on top of GaitParams: + wider, - narrower. Zero leaves the gait exactly as it is.
  //
  // Only a leg in SWING follows a change: it moves over during the swing and lands at the new width. A foot on the ground keeps the width
  // it landed with, so changing the command never drags a supporting foot sideways - the support widens step by step.
  // The sideways speed of a swinging foot is limited (stance_width_max_speed_m_s), so a command that jumps just before touchdown
  // cannot fling the foot. Meant for a learned policy: it decides WHEN the feet should go wider, the gait itself stays untouched.
  void setStanceWidthOffset( Real metres_per_side ) { stance_width_command_m = metres_per_side; }
  Real stanceWidthOffset() const { return stance_width_command_m; }
  Real legStanceWidthOffset( DogLegId leg_id ) const { return stance_width_leg_m[ static_cast<int>( leg_id ) ]; }

  // Leg pivots in the body frame, metres, indexed by DogLegId.
  // Required for the body-attitude part of the slope adaptation (a rotation about the body centre moves each leg's origin too).
  void setLegOrigins( std::array<Vector3, LEGS_COUNT> const& origins_m ) { leg_origins_m = origins_m; has_leg_origins = true; }

  // The centre of mass in the body frame, metres (RobotDogConfig::com_x_mm / com_y_mm; z is ignored).
  // Every foot target of every gait is moved by it: the body stands centred on its centre of mass instead of on the middle between
  // the hips, and the sway away from a lifted foot is counted from there. Constant, so it never moves a foot on its own;
  // the blend from the stand into a gait and the move back to the stand take it in and out. Zero = as before.
  void setComOffset( Vector3 const& com_m ) { com_offset_m = Vector3( com_m.x, com_m.y, 0.0 ); }
  Vector3 const& comOffset() const { return com_offset_m; }

  // Contact flags for the current control step, indexed by DogLegId.
  // Feed the sensor flags as they are: a policy trained on perfect contacts is the one that breaks on hardware.
  void setFootContacts( bool const contact[LEGS_COUNT] ) { for ( int i = 0; i < LEGS_COUNT; ++i ) foot_contact[i] = contact[i]; }

  void setGroundProbing( Real rate_m_s, Real max_m, Real press_m = 0.015f ) { probe_rate_m_s = rate_m_s; probe_max_m = max_m; probe_press_m = press_m; }

  Real probeDepth( DogLegId leg_id ) const { return probe_z_m[ static_cast<int>( leg_id ) ]; }
  Real probeRate () const { return probe_rate_m_s; }
  void setTouchdownEnabled( bool on ) { touchdown_enabled = on; }
  bool touchdownEnabled() const { return touchdown_enabled; }
  Real probeMax  () const { return probe_max_m;   }
  Real probePress() const { return probe_press_m; }

  // ----------------------------------------------------------------------------------------------------------------
  // Short human-readable name of a gait type, for HUDs and logs.
  static char const* gaitTypeName( DogGaitType type );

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

  // Actual blended params at the given moment (equals targetParams() outside transitions and stride fades)
  GaitParams currentParams( double global_time ) const { return getCurrentGeomParams( global_time ); }

  // Stride multiplier (step_length_x and step_length_y), faded from its value at global_time to `to`,
  // over duration_s starting at start_s (start_s may lie in the future: the value is held until then).
  //
  // Walking starts and stops through it. The stance trajectory is position-based, so a stride that changes at once moves the feet
  // that are on the ground relative to each other - drags them along the floor. Faded over a step period or longer, what remains is
  // a centimetre or two of position error per stance, and the next swing clears it.
  // The phases are not touched (unlike setParamsSmooth()), so nothing else about the gait changes. reset() restores 1, no fade.
  void   fadeStride( Real to, double start_s, double duration_s, double global_time );

  // The longest stretch of the cycle with all four feet down that starts right at a touchdown, in base-phase units (x period = seconds),
  // and the base phase it starts at. 0 when there is none (a four-beat gait with duty <= 0.75, a trot).
  static Real fourFeetWindow( GaitParams const& p, Real& out_start_base_phase );

  // Restarts the step cycle: from now on the phase is counted so that the base phase is `base_phase` at global_time.
  // Lets the caller start a gait at a chosen point of its cycle instead of wherever the clock happens to be. reset() restores the old clock.
  void restartCycleAt( double global_time, Real base_phase ) { phase_origin_s = global_time - double( base_phase ) * double( params.period ); }
  Real   strideScale( double global_time ) const;
  double strideFadeEndS() const { return stride_fade_start_s + stride_fade_duration_s; }

  Vector3 getFootTarget( DogLegId leg_id, double global_time, GaitCommand const& cmd ) const;

private:
  static GaitParams blendGaitParams( GaitParams const& a, GaitParams const& b, Real t );

  GaitParams getCurrentGeomParams( double global_time ) const; // blended params with the stride fade applied
  GaitParams getBlendedParams( double global_time ) const;     // blended params only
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

  Vector3 applySlope( DogLegId leg_id, Vector3 const& target ) const;
  Real    updateStanceWidth( DogLegId leg_id, GaitPhaseInfo const& phase_info, double global_time ) const;
  Vector3 applyGroundProbe( DogLegId leg_id, GaitPhaseInfo const& phase_info, double global_time, Vector3 const& target ) const;


  // static helper methods
  static Real smooth01( Real t );
  static Real swingXProgress01( Real t, Real arrive_phase );

  static Real skewedBump01( Real t, Real peak_pos );

private:
  Vector3 getBodyShift( double global_time, GaitCommand const& cmd ) const;
  static Real swaySwingWeight( Real local_phase );
};
