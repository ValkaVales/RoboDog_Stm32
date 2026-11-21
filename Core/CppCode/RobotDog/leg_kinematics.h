#pragma once

#include <zygo/physics/joint/joint_limits.h>
#include <zygo/physics/phys_consts.h>
#include <zygo/math/vector/vec3.h>

using namespace zygo;


// Which way the knee bends. This selects the PREFERRED IK branch.
enum class KneeBend
{
  BACKWARD, // knee points backward
  FORWARD   // knee points forward
};


// The leg uses ONE angle convention everywhere - IK/FK, motor backends, joint limits, addons, logs:
//
//   q0 > 0 swings the foot toward +Y (to the right),
//     q1 > 0 swings the foot toward +X (forward),
//   q2 is the knee bend relative to the thigh; the knee actuator angle a2 = q1 + q2 > 0 also means "forward".
//
// The real robot is set up this way (LegActuatorsGim::Setup::motorN_inverted + addons: "plus is right or forward").
// A platform whose hinges turn the other way flips them in ITS OWN backend (like motorN_inverted on stm32), not here.
//
//   joint_angle = sign * model_angle    (each sign is +1 or -1)
//
// The signs are kept as a hook, but they are all +1: the model frame IS the joint frame.
// They used to be (+1, -1, -1) to match the PC hinges built around +Y, which mirrored the real robot front<->back:
// a knee the model bent BACKWARD pointed forward on the hardware.
// NOTE: flipping a sign does NOT change which way the knee bends (that is KneeBend / the IK branch choice) -
// it mirrors the whole leg front<->back relative to the physical joints.
struct LegAxisSigns
{
  Real q0;
  Real q1;
  Real q2;

  LegAxisSigns()
    : q0 ( +1.0f )
    , q1 ( +1.0f )
    , q2 ( +1.0f )
  {
  }
};


struct LegKinematicsConfig
{
  Vector3 hip_offset_mm; // lateral offset from the q0 axis to the thigh plane
  Real    thigh_len_mm;  // L2
  Real    shin_len_mm;   // L3

  LegAxisSigns axis_signs;

  KneeBend preferred_knee;

  // false (default): inverse() uses ONLY the preferred_knee branch. A target that this branch cannot reach inside the joint limits
  // is reported as unreachable instead of being solved on the other branch.
  // Switching branches in the middle of a motion swings the knee through the straight-leg pose to the other side -
  // on the real robot that is a violent jerk at best. Example: a jump crouch that needs 61 deg of hip against a 60 deg limit.
  // true: the old behaviour, governed by the two thresholds below.
  bool allow_knee_branch_switch;

  // Only with allow_knee_branch_switch: the non-preferred branch is selected only if it saves at least this much total actuator travel
  Real branch_move_advantage_deg;

  // Only with allow_knee_branch_switch: for an unreachable point, the non-preferred branch can win if, after clamping to limits,
  // it brings the foot at least this much closer
  Real branch_position_advantage_mm;

  // Position differences below this are considered numerical noise
  Real position_error_epsilon_mm;

  LegKinematicsConfig(); // fills sensible defaults (current robot geometry)
};


class LegKinematics
{
private:
  struct PlanarIKSolution
  {
    Real q1;
    Real q2;
  };

  struct Candidate
  {
    bool valid;
    bool exactly_reachable;

    phys::JointAngles q;

    Real position_error;
    Real move_distance;

    Candidate()
      : valid             ( false )
      , exactly_reachable ( false )
      , position_error    ( 0.0f )
      , move_distance     ( 0.0f )
    {
    }
  };

private:
  LegKinematicsConfig config; // original values, mm / deg

  // the same, converted to meters / radians
  Vector3 hip_offset;   // config.hip_offset_mm, its z moved by length_trim_m
  Real length_trim_m;   // see setLengthTrimM()
  Real thigh_len;   // L2
  Real shin_len;    // L3

  Real branch_move_advantage_rad;
  Real branch_position_advantage_m;
  Real position_error_epsilon_m;

  phys::JointLimits const& lim0;
  phys::JointLimits const& lim1;
  phys::JointLimits const& lim2;

public:
  LegKinematics( LegKinematicsConfig const& config, phys::JointLimits const& lim0, phys::JointLimits const& lim1, phys::JointLimits const& lim2 );

  // Convenience overload with the old signature: default signs, knee backward
  LegKinematics( Vector3 const& hip_offset_mm, Real thigh_len_mm, Real shin_len_mm, phys::JointLimits const& lim0, phys::JointLimits const& lim1, phys::JointLimits const& lim2 );

  LegKinematicsConfig const& cfg() const { return config; }

  Vector3 const& hipOffset() const { return hip_offset; }
  Real thighLen() const { return thigh_len; }

  // Leg length trim, metres, + = the leg is made LONGER: the foot of every pose is that much further from the body.
  // For what the joint zeros cannot give: in the stand pose a degree of a hip or knee zero is ~0.9 mm of leg length,
  // so four legs calibrated with a plumb line differ by millimetres, and the body rocks onto one diagonal when a foot lifts.
  // Implemented as a shift of the hip point along the leg: forward() and inverse() see the same trimmed leg, so everything
  // above the kinematics - foot targets, read-backs, the gravity feed-forward - works with it unchanged.
  // Straight Legs (every joint at zero) is a joint-space pose: the trim does not change it.
  void setLengthTrimM( Real trim_m );
  Real lengthTrimM() const { return length_trim_m; }
  Real shinLen () const { return shin_len; }

  Vector3 hipOffsetMm() const { return hip_offset * MILLIMETERS_IN_METER; }
  Real    thighLenMm () const { return thigh_len  * MILLIMETERS_IN_METER; }
  Real    shinLenMm  () const { return shin_len   * MILLIMETERS_IN_METER; }

  // forward() and inverse() are exact inverses of each other: both go through the same model<->joint sign conversion.
  Vector3 forward( phys::JointAngles const& joint_q ) const;

  bool inverse(
    Vector3 const& foot,
    phys::JointAngles const& preferred_q,
    phys::JointAngles& out_q,
    bool use_closest_reachable = false
  ) const;

  bool inverseSimple( Vector3 const& foot, phys::JointAngles& out_q ) const;

  // The foot target pulled toward the hip pitch joint - in the leg's own plane, along the hip -> foot line, so the leg keeps its
  // direction and only gets shorter - just enough that reaching it leaves the knee bent by at least the minimum: min_front_rad for a
  // foot under or ahead of the hip, min_back_rad for one behind it (blended over the first 10 deg of the leg's tilt back).
  // Why two: these knees bend backward. A foot AHEAD of the hip has the vertical load in front of the knee, and the load folds the
  // knee the usual way - a nearly straight knee there is safe. A foot well BEHIND the hip (a front leg at the end of a long stride)
  // has the load passing behind the knee: it straightens the knee, and the give of the belt and the gears (~5 deg at 2-4 N*m)
  // takes a small bend through straight and beyond. Softly: from minimum + soft_rad of bend on, the distance is compressed (C1, tanh)
  // so that it approaches the limit and never jumps onto it. Closer targets come back unchanged. The leg length is so flat near straight (5 deg of bend: 0.3 mm shorter than straight,
  // 10 deg: 1.1 mm) that a target out of reach ends a fraction of a millimetre short of where the straight leg would have ended,
  // and a reachable one moves by 0.7 mm at most: it changes where the knee is, hardly where the foot is.
  Vector3 keepKneeBent( Vector3 const& foot, Real min_front_rad, Real min_back_rad, Real soft_rad ) const;

  // Joint torques, N*m, that HOLD a force applied to the foot from outside (the ground), given in the leg frame, N:
  //
  //     tau = -J(q)^T * F
  //
  // For a leg standing on level ground F = (0, 0, +Fz). The result is the generalized forces of q0/q1/q2;
  // LegTransmission::jointToActuatorTorques() turns them into the three actuator torques.
  // J is taken numerically from forward(), so it follows exactly the geometry, offsets and axis signs IK uses.
  void footForceToJointTorques( phys::JointAngles const& q, Vector3 const& force_on_foot_n, Real out_tau[3] ) const;

  bool isInsideLimits( phys::JointAngles const& q ) const;
  void clampToLimits ( phys::JointAngles& q ) const;

  phys::JointLimits const& limits0() const { return lim0; }
  phys::JointLimits const& limits1() const { return lim1; }
  phys::JointLimits const& limits2() const { return lim2; }

private:
  // joint_angle = sign * model_angle; signs are +-1, so both directions are the same multiply
  phys::JointAngles jointFromModel( phys::JointAngles const& model_q ) const;
  phys::JointAngles modelFromJoint( phys::JointAngles const& joint_q ) const;

  // FK in the model frame; inverse() solves exactly these equations
  Vector3 modelForward( phys::JointAngles const& model_q ) const;

  Real calcAnglesError( phys::JointAngles const& q ) const;

  int solvePlanarIK_BothBranches(
    Real x,
    Real z,
    Real L2,
    Real L3,
    PlanarIKSolution out_solutions[2]
  ) const;

  bool isBetterInsideBranch( Candidate const& candidate, Candidate const& current_best ) const;
};

