#pragma once

#include "PhysicsEngine/structs.h"
#include "PhysicsEngine/consts.h"
#include <MyMath/Vector/vector3f.h>


class LegKinematics
{
private:
  struct PlanarIKSolution
  {
    float q1;
    float q2;
  };

  struct Candidate
  {
    bool valid;
    bool exactly_reachable;

    JointAngles q;

    float position_error;
    float move_distance;

    Candidate()
      : valid             ( false )
      , exactly_reachable ( false )
      , position_error    ( 0.0f )
      , move_distance     ( 0.0f )
    {
    }
  };

private:
  Vector3f hip_offset; // боковой вынос от оси q0 до плоскости бедра
  float thigh_len;   // L2
  float shin_len;    // L3

  JointLimits const& lim0;
  JointLimits const& lim1;
  JointLimits const& lim2;

public:
  LegKinematics( Vector3f const& hip_offset_mm, float thigh_len_mm, float shin_len_mm, JointLimits const& lim0, JointLimits const& lim1, JointLimits const& lim2 );

  Vector3f const& hipOffset() const { return hip_offset; }
  float thighLen() const { return thigh_len; }
  float shinLen () const { return shin_len; }

  Vector3f hipOffsetMm() const { return hip_offset * MILLIMETERS_IN_METER; }
  float thighLenMm() const { return thigh_len * MILLIMETERS_IN_METER; }
  float shinLenMm () const { return shin_len * MILLIMETERS_IN_METER; }

  Vector3f forward( JointAngles const& q ) const;

  bool inverse(
    Vector3f const& foot,
    JointAngles const& preferred_q,
    JointAngles& out_q,
    bool use_closest_reachable = false
  ) const;

  bool inverseSimple( Vector3f const& foot, JointAngles& out_q ) const;

  bool isInsideLimits( JointAngles const& q ) const;
  void clampToLimits( JointAngles& q ) const;

  JointLimits const& limits0() const { return lim0; }
  JointLimits const& limits1() const { return lim1; }
  JointLimits const& limits2() const { return lim2; }

private:
  float calcAnglesError( JointAngles const& q ) const;

  int solvePlanarIK_BothBranches(
    float x,
    float z,
    float L2,
    float L3,
    PlanarIKSolution out_solutions[2]
  ) const;

  static bool  isBetterInsideBranch( Candidate const& candidate, Candidate const& current_best );
  static float actuatorMoveDistance( JointAngles const& a, JointAngles const& b );

};

