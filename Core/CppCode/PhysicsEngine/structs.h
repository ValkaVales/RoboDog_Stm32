#pragma once

#include <zygo/core/types.h>

using namespace zygo;


struct JointLimits
{
  Real min_angle_rad;
  Real max_angle_rad;

  JointLimits();
  JointLimits( Real min_angle_deg, Real max_angle_deg );

  bool insideLimits( Real angle ) const;
  Real angleError( Real angle ) const;

  Real minAngleDeg() const;
  Real maxAngleDeg() const;
};


struct JointAngles
{
  // in radians
  Real q0; // abduction
  Real q1; // hip
  Real q2; // knee

  JointAngles();
  JointAngles( Real q0_deg, Real q1_deg, Real q2_deg );
};

