#pragma once


struct JointLimits
{
  float min_angle_rad;
  float max_angle_rad;

  JointLimits();
  JointLimits( float min_angle_deg, float max_angle_deg );

  bool insideLimits( float angle ) const;
  float angleError( float angle ) const;

  float minAngleDeg() const;
  float maxAngleDeg() const;
};


struct JointAngles
{
  // in radians
  float q0; // abduction
  float q1; // hip
  float q2; // knee

  JointAngles();
  JointAngles( float q0_deg, float q1_deg, float q2_deg );
};

