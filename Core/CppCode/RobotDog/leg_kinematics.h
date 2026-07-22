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


// The leg uses two angle conventions:
//
//   MODEL frame — the frame of the analytical IK/FK math:
//     q1 > 0 swings the foot toward +X (forward),
//     q2 is the knee bend relative to the thigh,
//     q0 rotates the leg plane around the X axis.
//
//   MOTOR frame — what HingeJoint / MotorJointController actually see.
//     The hip and knee hinges rotate around the +Y axis, where a positive
//     angle swings the foot toward -X (right-hand rule), so these two
//     motors are inverted relative to the model.
//
//   motor_angle = sign * model_angle    (each sign is +1 or -1)
//
// These signs used to be hard-coded minuses inside inverse().
// NOTE: flipping a sign does NOT change which way the knee bends
// (that is KneeBend / the IK branch choice) — it mirrors the whole leg
// front<->back relative to the physical joints, which breaks the gait.
struct LegAxisSigns
{
  Real q0;
  Real q1;
  Real q2;

  LegAxisSigns()
    : q0 ( +1.0f )
    , q1 ( -1.0f )
    , q2 ( -1.0f )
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

  // The non-preferred branch is selected only if it saves at least this much total actuator travel
  Real branch_move_advantage_deg;

  // For an unreachable point, the non-preferred branch can win if, after clamping to limits, it brings the foot at least this much closer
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
  Vector3 hip_offset;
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
  Real shinLen () const { return shin_len; }

  Vector3 hipOffsetMm() const { return hip_offset * MILLIMETERS_IN_METER; }
  Real    thighLenMm () const { return thigh_len  * MILLIMETERS_IN_METER; }
  Real    shinLenMm  () const { return shin_len   * MILLIMETERS_IN_METER; }

  // forward() and inverse() are exact inverses of each other: both go through the same model<->motor sign conversion.
  Vector3 forward( phys::JointAngles const& motor_q ) const;

  bool inverse(
    Vector3 const& foot,
    phys::JointAngles const& preferred_q,
    phys::JointAngles& out_q,
    bool use_closest_reachable = false
  ) const;

  bool inverseSimple( Vector3 const& foot, phys::JointAngles& out_q ) const;

  bool isInsideLimits( phys::JointAngles const& q ) const;
  void clampToLimits ( phys::JointAngles& q ) const;

  phys::JointLimits const& limits0() const { return lim0; }
  phys::JointLimits const& limits1() const { return lim1; }
  phys::JointLimits const& limits2() const { return lim2; }

private:
  // motor_angle = sign * model_angle; signs are +-1, so both directions are the same multiply
  phys::JointAngles motorFromModel( phys::JointAngles const& model_q ) const;
  phys::JointAngles modelFromMotor( phys::JointAngles const& motor_q ) const;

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
  static Real actuatorMoveDistance( phys::JointAngles const& a, phys::JointAngles const& b );
};

