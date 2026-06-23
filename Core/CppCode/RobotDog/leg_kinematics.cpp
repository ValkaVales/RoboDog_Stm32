#include "leg_kinematics.h"
#include <Common/common.h>
#include <MyMath/common/base.h>
#include <math.h>


const float LEG_KINEMATICS_EPSILON = 1e-6f;

// An alternative branch is selected only if it saves at least 30 degrees of total drive movement
const float KNEE_FORWARD_MOVE_ADVANTAGE = DEG2RAD( 30.0f );

// For an unreachable point, an alternative branch can win if, after limiting the angles, it brings the foot at least 10 mm closer
const float KNEE_FORWARD_POSITION_ADVANTAGE = 0.010f;

// Differences less than 0.5 mm are considered numerical noise
const float POSITION_ERROR_EPSILON = 0.0005f;


LegKinematics::LegKinematics( Vector3f const& hip_offset_mm, float thigh_len_mm, float shin_len_mm, JointLimits const& lim0, JointLimits const& lim1, JointLimits const& lim2 )
  : hip_offset  ( hip_offset_mm / MILLIMETERS_IN_METER )
  , thigh_len   ( thigh_len_mm  / MILLIMETERS_IN_METER )
  , shin_len    ( shin_len_mm   / MILLIMETERS_IN_METER )

  , lim0 ( lim0 )
  , lim1 ( lim1 )
  , lim2 ( lim2 )
{
}

Vector3f LegKinematics::forward( JointAngles const& q ) const
{
  float q0 = -q.q0;
  float q1 =  q.q1;
  float q2 =  q.q2;

  float L2 = thigh_len;
  float L3 = shin_len;

  float x_plane = L2 * sinf(q1) + L3 * sinf(q1 + q2);
  float z_plane = L2 * cosf(q1) + L3 * cosf(q1 + q2);

  float px = hip_offset.x + x_plane;
  float py = hip_offset.y;
  float pz = hip_offset.z - z_plane;

  float sin0 = sinf( q0 );
  float cos0 = cosf( q0 );

  return Vector3f(
    px,
    sin0 * pz + cos0 * py,
    cos0 * pz - sin0 * py
    );
}

/*
static float angleDist2( JointAngles const& a, JointAngles const& b )
{
  float d0 = angleDistance( a.q0, b.q0 );
  float d1 = angleDistance( a.q1, b.q1 );
  float d2 = angleDistance( a.q2, b.q2 );

  return sqr( d0 ) + sqr( d1 ) + sqr( d2 );
}
*/

float LegKinematics::actuatorMoveDistance( JointAngles const& a, JointAngles const& b )
{
  float d0 = angleDistance( a.q0, b.q0 );
  float d1 = angleDistance( a.q1, b.q1 );

  // The third motor is controlled by angle q1 + q2
  float d2 = angleDistance( a.q1 + a.q2, b.q1 + b.q2 );

  return sqrtf( sqr(d0) + sqr(d1) + sqr(d2) );
}


bool LegKinematics::isBetterInsideBranch( Candidate const& candidate, Candidate const& current_best )
{
  if ( !current_best.valid )
    return true;

  // An exact solution is always better than an approximate one
  if ( candidate.exactly_reachable != current_best.exactly_reachable )
    return candidate.exactly_reachable;

  // For approximate solutions, we first minimize the foot position error
  if ( !candidate.exactly_reachable )
  {
    float error_difference = candidate.position_error - current_best.position_error;

    if ( fabsf( error_difference ) > POSITION_ERROR_EPSILON )
      return error_difference < 0.0f;
  }

  // If the accuracy is the same, we select a smaller drive displacement
  return candidate.move_distance < current_best.move_distance;
};

bool LegKinematics::inverseSimple( Vector3f const& foot, JointAngles& out_q ) const
{
  JointAngles preferred;
  return inverse( foot, preferred, out_q );
}

bool LegKinematics::inverse(
  Vector3f const& foot,
  JointAngles const& preferred_q,
  JointAngles& out_q,
  bool use_closest_reachable
) const
{
  const bool only_reachable_solutions = !use_closest_reachable;

  // [0] — q2a, knee back
  // [1] — q2b, knee forward
  Candidate best_branch[2];

  // X-projection in the plane of the hip
  float x_plane = foot.x - hip_offset.x;

  // In the YZ plane the following are known:
  //    y =  cos(q0i)*hip_offset.y + sin(q0i)*pz
  //    z = -sin(q0i)*hip_offset.y + cos(q0i)*pz
  //
  // => length is preserved:
  //    y^2 + z^2 = hip_offset.y^2 + pz^2
  float yz2 = sqr( foot.y ) + sqr( foot.z );
  float py = hip_offset.y;
  float pz2 = yz2 - sqr( py );

  if ( pz2 < -LEG_KINEMATICS_EPSILON )
    return false;

  if ( pz2 < 0.0f )
    pz2 = 0.0f;

  float pz_abs = sqrtf( pz2 );

  // Try both branches of pz: + and -
  float pz_candidates[2] = { +pz_abs, -pz_abs };


  for ( int i = 0; i < 2; ++i )
  {
    float pz = pz_candidates[i];

    // Find the inner q0i from:   [y z]^T = R(-q0i) * [py pz]^T
    float ang_world = atan2f( foot.y, foot.z );
    float ang_local = atan2f( py, pz );
    float q0_internal = normalizeAnglePi( ang_local - ang_world );

    // Recover z_plane from pz
    float z_plane = hip_offset.z - pz;

    // Solve planar IK
    PlanarIKSolution sols[2];

    int sol_count = solvePlanarIK_BothBranches( x_plane, z_plane, thigh_len, shin_len, sols );

    for ( int k = 0; k < sol_count; ++k )
    {
      JointAngles raw_q;
      raw_q.q0 = q0_internal;
      raw_q.q1 = sols[k].q1;
      raw_q.q2 = sols[k].q2;

      bool exactly_reachable = isInsideLimits( raw_q );
      if ( only_reachable_solutions && !exactly_reachable )
        continue;

      Candidate candidate;

      candidate.valid = true;
      candidate.exactly_reachable = exactly_reachable;
      candidate.q = raw_q;

      // If the analytical solution goes beyond the limits, we convert it into an acceptable configuration
      if ( !exactly_reachable )
        clampToLimits( candidate.q );

      Vector3f resulting_foot = forward( candidate.q );

      candidate.position_error = resulting_foot.distTo( foot );
      candidate.move_distance = actuatorMoveDistance( candidate.q, preferred_q );

      // k == 0 — q2a, knee back
      // k == 1 — q2b, knee forward
      if ( isBetterInsideBranch( candidate, best_branch[k] ) )
        best_branch[k] = candidate;
    }
  }

  Candidate const& knee_back    = best_branch[0];
  Candidate const& knee_forward = best_branch[1];

  if ( !knee_back.valid && !knee_forward.valid )
    return false;

  Candidate const* selected = nullptr;

  if ( !knee_back.valid ) // There is no "knee back" solution at all
    selected = &knee_forward;
  else
  if ( !knee_forward.valid )
    selected = &knee_back;
  else
  if ( knee_back.exactly_reachable != knee_forward.exactly_reachable )
  {
    // An exact solution takes precedence over a solution constrained by limits
    selected = knee_back.exactly_reachable
        ? &knee_back
        : &knee_forward;
  } else
  {
    // By default, we select the knee back
    selected = &knee_back;

    // For an unreachable goal, we allow the front branch to win if it is significantly closer to the goal
    if ( !knee_back.exactly_reachable
       && knee_forward.position_error + KNEE_FORWARD_POSITION_ADVANTAGE < knee_back.position_error )
    {
      selected = &knee_forward;
    } else
    // For both variations, we allow the front branch to win if it requires significantly less movement
    if ( knee_forward.move_distance + KNEE_FORWARD_MOVE_ADVANTAGE < knee_back.move_distance )
      selected = &knee_forward;
  }

  out_q = selected->q;
  return true;
}

int LegKinematics::solvePlanarIK_BothBranches(
  float x,
  float z,
  float L2,
  float L3,
  PlanarIKSolution out_solutions[2]
) const
{
  const float eps = 1e-9f;

  float d2 = sqr( x ) + sqr( z );
  float d = sqrtf( d2 );

  if ( d > L2 + L3 + eps ) return 0;
  if ( d < fabsf( L2 - L3 ) - eps ) return 0;

  float c2 = (d2 - sqr(L2) - sqr(L3)) / (2.0 * L2 * L3);
  toRange( c2, -1.0f, 1.0f );

  float q2a =  acosf( c2 );
  float q2b = -acosf( c2 );

  int count = 0;

  auto addSolution = [&]( float q2 )
    {
      float alpha = atan2f( x, z );
      float beta = atan2f( L3 * sinf( q2 ), L2 + L3 * cosf( q2 ) );

      PlanarIKSolution s;
      s.q1 = alpha - beta;
      s.q2 = q2;

      out_solutions[count++] = s;
    };

  addSolution( q2a );

  // If it is almost the same branch (for example, an almost completely straightened leg), we do not duplicate the second one.
  if ( fabsf( q2b - q2a ) > 1e-6f )
    addSolution( q2b );

  return count;
}

bool LegKinematics::isInsideLimits( JointAngles const& q ) const
{
  return
    lim0.insideLimits( q.q0 ) &&
    lim1.insideLimits( q.q1 ) &&
    lim2.insideLimits( q.q2 );
}

float LegKinematics::calcAnglesError( JointAngles const& q ) const
{
  return
    lim0.angleError( q.q0 ) +
    lim1.angleError( q.q1 ) +
    lim2.angleError( q.q2 );
}

void LegKinematics::clampToLimits( JointAngles& q ) const
{
  toRange( q.q0, lim0.min_angle_rad, lim0.max_angle_rad );
  toRange( q.q1, lim1.min_angle_rad, lim1.max_angle_rad );
  toRange( q.q2, lim2.min_angle_rad, lim2.max_angle_rad );
}

