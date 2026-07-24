#pragma once

#include <zygo/physics/phys_consts.h>
#include <zygo/physics/joint/joint_limits.h>
#include <zygo/math/common/angle.h>
#include <zygo/math/common/scalar.h>
#include <cmath>

using namespace zygo;


// Output angles of the three physical leg actuators.
// They are deliberately separate from phys::JointAngles:
//   q2 is the knee angle relative to the thigh;
//   a2 is the absolute output angle of the third actuator.
struct LegActuatorAngles
{
  Real a0;
  Real a1;
  Real a2;
};


// Mechanical transmission of the current robot leg.
// Keep this mapping in one place: both the real GIM backend and IK branch scoring use it.
class LegTransmission
{
public:
  static LegActuatorAngles jointToActuatorRad( phys::JointAngles const& q )
  {
    LegActuatorAngles a;
    a.a0 = q.q0;
    a.a1 = q.q1;
    a.a2 = q.q1 + q.q2;
    return a;
  }

  static phys::JointAngles actuatorToJointRad( LegActuatorAngles const& a )
  {
    return phys::JointAngles::fromRad(
      a.a0,
      a.a1,
      a.a2 - a.a1
    );
  }

  // Euclidean distance in the output-angle space of the REAL three actuators.
  // PC uses the same metric intentionally, so its IK branch choice matches the real robot.
  static Real actuatorMoveDistance( phys::JointAngles const& from_q, phys::JointAngles const& to_q )
  {
    LegActuatorAngles const from = jointToActuatorRad( from_q );
    LegActuatorAngles const to   = jointToActuatorRad( to_q );

    Real const d0 = angleDistance( from.a0, to.a0 );
    Real const d1 = angleDistance( from.a1, to.a1 );
    Real const d2 = angleDistance( from.a2, to.a2 );

    return std::sqrt( sqr(d0) + sqr(d1) + sqr(d2) );
  }
};
