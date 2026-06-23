#include "leg_kinematics.h"
#include <Common/common.h>
#include <MyMath/common/base.h>
#include <math.h>
//#include "../physics_engine/consts.h"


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
  float q1 = -q.q1;
  float q2 = -q.q2;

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


static float angleDist2( JointAngles const& a, JointAngles const& b )
{
  float d0 = angleDistance( a.q0, b.q0 );
  float d1 = angleDistance( a.q1, b.q1 );
  float d2 = angleDistance( a.q2, b.q2 );

  return sqr( d0 ) + sqr( d1 ) + sqr( d2 );
}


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
  bool only_reachable_solutions = !use_closest_reachable;

  const float eps = 1e-6;

  // 1. X-проекция в плоскости бедра
  float x_plane = foot.x - hip_offset.x;

  // 2. В плоскости YZ известны:
  //    y = cos(q0i)*hip_offset.y + sin(q0i)*pz
  //    z = -sin(q0i)*hip_offset.y + cos(q0i)*pz
  //
  //    => длина сохраняется:
  //    y^2 + z^2 = hip_offset.y^2 + pz^2
  float yz2 = sqr( foot.y ) + sqr( foot.z );
  float py  = hip_offset.y;

  float pz2 = yz2 - sqr( py );
  if ( pz2 < -eps )
    return false;

  if ( pz2 < 0.0 )
    pz2 = 0.0;

  float pz_abs = sqrtf( pz2 );

  // Попробуем обе ветки pz: + и -
  float pz_candidates[2] = { +pz_abs, -pz_abs };

  bool found = false;
  bool best_is_reachable = false;
  float best_score = 1e100;
  JointAngles best_q{};

  for ( int i = 0; i < 2; ++i )
  {
    float pz = pz_candidates[i];

    // 3. Найти внутренний q0i из:
    //    [y z]^T = R(-q0i) * [py pz]^T
    //
    //    angle([y z]) = angle([py pz]) - q0i
    //    => q0i = angle([py pz]) - angle([y z]) ??? check carefully
    //
    // Лучше через atan2:
    float ang_world = atan2f( foot.y, foot.z );
    float ang_local = atan2f( py, pz );
    float q0_internal = normalizeAnglePi( ang_local - ang_world );

    // 4. Из pz восстановить z_plane
    float z_plane = hip_offset.z - pz;

    // 5. Решить planar IK
    PlanarIKSolution sols[2];

    int sol_count = solvePlanarIK_BothBranches(
      x_plane,
      z_plane,
      thigh_len,
      shin_len,
      sols
    );

    for ( int k = 0; k < sol_count; ++k )
    {
      JointAngles q;
      q.q0 = q0_internal;
      q.q1 = -sols[k].q1;
      q.q2 = -sols[k].q2;

      // for DEBUG only:
      //float q0_deg = RAD2DEG( q.q0 );
      //float q1_deg = RAD2DEG( q.q1 );
      //float q2_deg = RAD2DEG( q.q2 );

      bool is_reachable = isInsideLimits( q );
      if ( only_reachable_solutions && !is_reachable )
        continue;

      float angles_error = calcAnglesError( q );

      Vector3f p2 = forward( q );
      float err =
        sqrt(
          sqr( p2.x - foot.x ) +
          sqr( p2.y - foot.y ) +
          sqr( p2.z - foot.z )
        );

      float score =
          angles_error * 10000.0
        + err * 1000.0
        + angleDist2( q, preferred_q );

      if ( score < best_score )
      {
        best_score = score;
        best_q = q;
        found = true;
        best_is_reachable = is_reachable;
      }
    }
  }

  if ( !found )
    return false;

  if ( !best_is_reachable )
  {
    // TODO!
  }

  out_q = best_q;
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

  //addSolution( q2a );
  addSolution( q2b );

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

/*
void LegKinematics::setLimits( JointLimits const& new_lim0, JointLimits const& new_lim1, JointLimits const& new_lim2 )
{
  lim0 = new_lim0;
  lim1 = new_lim1;
  lim2 = new_lim2;
}
*/
/*
void LegKinematics::setJointLimits(
  JointLimits new_lim0,
  JointLimits new_lim1,
  JointLimits new_lim2
)
{
  lim0 = new_lim0;
  lim1 = new_lim1;
  lim2 = new_lim2;
}
*/
