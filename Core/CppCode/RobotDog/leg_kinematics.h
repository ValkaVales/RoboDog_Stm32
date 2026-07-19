#pragma once

#include <zygo/physics/joint/joint_limits.h>
#include <zygo/physics/phys_consts.h>
#include <zygo/math/vector/vec3.h>

using namespace zygo;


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
  Vector3 hip_offset; // боковой вынос от оси q0 до плоскости бедра
  Real thigh_len;   // L2
  Real shin_len;    // L3

  phys::JointLimits const& lim0;
  phys::JointLimits const& lim1;
  phys::JointLimits const& lim2;

public:
  LegKinematics( Vector3 const& hip_offset_mm, Real thigh_len_mm, Real shin_len_mm, phys::JointLimits const& lim0, phys::JointLimits const& lim1, phys::JointLimits const& lim2 );

  Vector3 const& hipOffset() const { return hip_offset; }
  Real thighLen() const { return thigh_len; }
  Real shinLen () const { return shin_len; }

  Vector3 hipOffsetMm() const { return hip_offset * MILLIMETERS_IN_METER; }
  Real thighLenMm() const { return thigh_len * MILLIMETERS_IN_METER; }
  Real shinLenMm () const { return shin_len * MILLIMETERS_IN_METER; }

  Vector3 forward( phys::JointAngles const& q ) const;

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
  Real calcAnglesError( phys::JointAngles const& q ) const;

  int solvePlanarIK_BothBranches(
    Real x,
    Real z,
    Real L2,
    Real L3,
    PlanarIKSolution out_solutions[2]
  ) const;

  static bool  isBetterInsideBranch( Candidate const& candidate, Candidate const& current_best );
  static Real actuatorMoveDistance( phys::JointAngles const& a, phys::JointAngles const& b );
};

