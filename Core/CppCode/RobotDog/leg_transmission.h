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


// Torques of the same three actuators, N*m at the gearbox OUTPUT, in the sign convention of LegActuatorAngles:
// positive pushes toward a growing actuator angle ("right" / "forward"). The backends convert to their motor frames.
struct LegActuatorTorques
{
  Real t0 = 0.0f;
  Real t1 = 0.0f;
  Real t2 = 0.0f;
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

  // Joint torques (the generalized forces of q0, q1, q2) -> actuator torques.
  // Virtual work, tau_q . dq = tau_a . da, with a2 = q1 + q2 gives
  //   tau_q0 = tau_a0,   tau_q1 = tau_a1 + tau_a2,   tau_q2 = tau_a2
  // and therefore
  //   tau_a0 = tau_q0,   tau_a1 = tau_q1 - tau_q2,   tau_a2 = tau_q2.
  static LegActuatorTorques jointToActuatorTorques( Real tau_q0, Real tau_q1, Real tau_q2 )
  {
    LegActuatorTorques t;
    t.t0 = tau_q0;
    t.t1 = tau_q1 - tau_q2;
    t.t2 = tau_q2;
    return t;
  }

  // Euclidean distance in the output-angle space of the REAL three actuators.
  // PC uses the same metric intentionally, so its IK branch choice matches the real robot.
  //
  // The differences are LINEAR, without 2*pi wrapping, and that is deliberate.
  // Every joint is mechanically limited to less than one turn, so there is no wrap-around to resolve;
  // and the knee actuator angle a2 = q1 + q2 spans about [-3.41, +3.93] rad, which is WIDER than +-pi.
  // A wrapping metric (angleDistance folds into [0, pi]) would report a short way around that the belt-driven actuator physically cannot take,
  // and would price a huge leg swing as almost free - exactly the wrong IK branch.
  // LegActuatorsSim::applyBeltDriveSpeeds() measures a2 the same linear way.
  //
  // Precondition: both angle sets are canonical, i.e. q1 already normalized into (-pi, pi] (see LegKinematics::solvePlanarIK_BothBranches) and inside the joint limits.
  static Real actuatorMoveDistance( phys::JointAngles const& from_q, phys::JointAngles const& to_q )
  {
    LegActuatorAngles const from = jointToActuatorRad( from_q );
    LegActuatorAngles const to   = jointToActuatorRad( to_q );

    //Real const d0 = angleDistance( from.a0, to.a0 );
    //Real const d1 = angleDistance( from.a1, to.a1 );
    //Real const d2 = angleDistance( from.a2, to.a2 );

    Real const d0 = to.a0 - from.a0;
    Real const d1 = to.a1 - from.a1;
    Real const d2 = to.a2 - from.a2;

    return std::sqrt( sqr(d0) + sqr(d1) + sqr(d2) );
  }
};
