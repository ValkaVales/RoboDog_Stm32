#include "leg_kinematics.h"
#include "leg_transmission.h"
#include <zygo/math/common/scalar.h>
#include <zygo/math/common/angle.h>
#include <math.h>
#include <zygo/physics/phys_consts.h>


const Real LEG_KINEMATICS_EPSILON = 1e-6f;

// An alternative branch is selected only if it saves at least 30 degrees of total drive movement
//const Real KNEE_FORWARD_MOVE_ADVANTAGE = DEG2RAD( 60.0f );

// For an unreachable point, an alternative branch can win if, after limiting the angles, it brings the foot at least 10 mm closer
//const Real KNEE_FORWARD_POSITION_ADVANTAGE = 0.010f;

// Differences less than 0.5 mm are considered numerical noise
//const Real POSITION_ERROR_EPSILON = 0.0005f;


LegKinematicsConfig::LegKinematicsConfig()
  : hip_offset_mm ( 0.0f, 0.0f, -60.0f )
  , thigh_len_mm  ( 159.0f )
  , shin_len_mm   ( 139.0f )

  , preferred_knee ( KneeBend::BACKWARD )
  , allow_knee_branch_switch ( false )

  , branch_move_advantage_deg     ( 60.0f )
  , branch_position_advantage_mm  ( 10.0f )
  , position_error_epsilon_mm     ( 0.5f )
{
}


LegKinematics::LegKinematics( LegKinematicsConfig const& config, phys::JointLimits const& lim0, phys::JointLimits const& lim1, phys::JointLimits const& lim2 )
  : config ( config )

  , hip_offset  ( config.hip_offset_mm / MILLIMETERS_IN_METER )
  , length_trim_m ( 0.0f )
  , thigh_len   ( config.thigh_len_mm  / MILLIMETERS_IN_METER )
  , shin_len    ( config.shin_len_mm   / MILLIMETERS_IN_METER )

  , branch_move_advantage_rad   ( DEG2RAD( config.branch_move_advantage_deg ) )
  , branch_position_advantage_m ( config.branch_position_advantage_mm / MILLIMETERS_IN_METER )
  , position_error_epsilon_m    ( config.position_error_epsilon_mm    / MILLIMETERS_IN_METER )

  , lim0 ( lim0 )
  , lim1 ( lim1 )
  , lim2 ( lim2 )
{
}

// The hip point sits BELOW the abduction axis (hip_offset.z < 0) and the chain hangs from it: moving the point UP by t (z less negative)
// makes the chain reach t further for the same foot, i.e. the real leg - whose hip point has not moved - ends t lower: longer by t.
void LegKinematics::setLengthTrimM( Real trim_m )
{
  length_trim_m = std::isfinite( trim_m ) ? trim_m : 0.0f;
  hip_offset.z  = config.hip_offset_mm.z / MILLIMETERS_IN_METER + length_trim_m;
}

static LegKinematicsConfig makeConfigFromGeometry( Vector3 const& hip_offset_mm, Real thigh_len_mm, Real shin_len_mm )
{
  LegKinematicsConfig c;
  c.hip_offset_mm = hip_offset_mm;
  c.thigh_len_mm  = thigh_len_mm;
  c.shin_len_mm   = shin_len_mm;
  return c;
}

LegKinematics::LegKinematics( Vector3 const& hip_offset_mm, Real thigh_len_mm, Real shin_len_mm, phys::JointLimits const& lim0, phys::JointLimits const& lim1, phys::JointLimits const& lim2 )
  : LegKinematics( makeConfigFromGeometry( hip_offset_mm, thigh_len_mm, shin_len_mm ), lim0, lim1, lim2 )
{
}


// ------------------------------------------------------------------------------------------------- model <-> joint

phys::JointAngles LegKinematics::jointFromModel( phys::JointAngles const& model_q ) const
{
  LegAxisSigns const& s = config.axis_signs;

  phys::JointAngles q;
  q.q0 = s.q0 * model_q.q0;
  q.q1 = s.q1 * model_q.q1;
  q.q2 = s.q2 * model_q.q2;
  return q;
}

phys::JointAngles LegKinematics::modelFromJoint( phys::JointAngles const& joint_q ) const
{
  // signs are +-1, so the inverse conversion is the same multiply
  return jointFromModel( joint_q );
}

// ------------------------------------------------------------------------------------------------- forward

Vector3 LegKinematics::modelForward( phys::JointAngles const& q ) const
{
  Real L2 = thigh_len;
  Real L3 = shin_len;

  // planar chain in the thigh plane
  Real x_plane = L2 * std::sin( q.q1 ) + L3 * std::sin( q.q1 + q.q2 );
  Real z_plane = L2 * std::cos( q.q1 ) + L3 * std::cos( q.q1 + q.q2 );

  Real px = hip_offset.x + x_plane;
  Real py = hip_offset.y;
  Real pz = hip_offset.z - z_plane;

  // abduction: [y z]^T = R(-q0) * [py pz]^T — the exact relation inverse() solves for q0
  Real sin0 = std::sin( q.q0 );
  Real cos0 = std::cos( q.q0 );

  return Vector3(
    px,
    cos0 * py - sin0 * pz,
    sin0 * py + cos0 * pz
    );
    //sin0 * pz + cos0 * py,
    //cos0 * pz - sin0 * py
}

Vector3 LegKinematics::forward( phys::JointAngles const& joint_q ) const
{
  return modelForward( modelFromJoint( joint_q ) );
}

void LegKinematics::footForceToJointTorques( phys::JointAngles const& q, Vector3 const& force_on_foot_n, Real out_tau[3] ) const
{
  // Central differences. 1 mrad moves the foot by ~0.3 mm: far above float rounding,
  // while the O(h^2) truncation error stays around 1e-7 of the torque.
  const double h = 1e-3;

  for ( int i = 0; i < 3; ++i )
  {
    phys::JointAngles qp = q;
    phys::JointAngles qm = q;

    auto& p = ( i == 0 ) ? qp.q0 : ( i == 1 ) ? qp.q1 : qp.q2;
    auto& m = ( i == 0 ) ? qm.q0 : ( i == 1 ) ? qm.q1 : qm.q2;
    p += h;
    m -= h;

    const Vector3 column = ( forward( qp ) - forward( qm ) ) / Real( 2.0 * h ); // d foot / d q_i

    out_tau[i] = -( column * force_on_foot_n ); // Vector3 * Vector3 is the dot product
  }
}


// ------------------------------------------------------------------------------------------------- inverse

bool LegKinematics::isBetterInsideBranch( Candidate const& candidate, Candidate const& current_best ) const
{
  if ( !current_best.valid )
    return true;

  // An exact solution is always better than an approximate one
  if ( candidate.exactly_reachable != current_best.exactly_reachable )
    return candidate.exactly_reachable;

  // For approximate solutions, we first minimize the foot position error
  if ( !candidate.exactly_reachable )
{
    Real error_difference = candidate.position_error - current_best.position_error;

    if ( std::fabs( error_difference ) > position_error_epsilon_m )
      return error_difference < REAL_ZERO;
  }

  // If the accuracy is the same, we select a smaller drive displacement
  return candidate.move_distance < current_best.move_distance;
}

bool LegKinematics::inverseSimple( Vector3 const& foot, phys::JointAngles& out_q ) const
{
  phys::JointAngles preferred;
  return inverse( foot, preferred, out_q );
}

bool LegKinematics::inverse(
  Vector3 const& foot,
  phys::JointAngles const& preferred_q,
  phys::JointAngles& out_q,
  bool use_closest_reachable
) const
{
  const bool only_reachable_solutions = !use_closest_reachable;

  // [0] — q2a, knee backward
  // [1] — q2b, knee forward
  Candidate best_branch[2];

  // X-projection in the plane of the hip
  Real x_plane = foot.x - hip_offset.x;

  // In the YZ plane the following are known:
  //    y = cos(q0i)*hip_offset.y + sin(q0i)*pz
  //    z = -sin(q0i)*hip_offset.y + cos(q0i)*pz
  //
  // => length is preserved:
  //    y^2 + z^2 = hip_offset.y^2 + pz^2
  Real yz2 = sqr( foot.y ) + sqr( foot.z );
  Real py  = hip_offset.y;
  Real pz2 = yz2 - sqr( py );

  if ( pz2 < -LEG_KINEMATICS_EPSILON )
    return false;

  applyMin( pz2, REAL_ZERO );

  Real pz_abs = std::sqrt( pz2 );

  // Try both branches of pz: + and -
  Real pz_candidates[2] = { +pz_abs, -pz_abs };


  for ( int i = 0; i < 2; ++i )
  {
    Real pz = pz_candidates[i];

    // Find the model q0 from:   [y z]^T = R(-q0) * [py pz]^T
    Real ang_world = std::atan2( foot.y, foot.z );
    Real ang_local = std::atan2( py, pz );
    Real q0_model  = normalizeAnglePi( ang_local - ang_world );

    // Recover z_plane from pz
    Real z_plane = hip_offset.z - pz;

    // Solve planar IK
    PlanarIKSolution sols[2];

    int sol_count = solvePlanarIK_BothBranches( x_plane, z_plane, thigh_len, shin_len, sols );

    for ( int k = 0; k < sol_count; ++k )
    {
      // The solver works in the model frame; motors live in the motor frame.
      // This conversion is the ONLY place where the axis signs are applied.
      phys::JointAngles raw_q = jointFromModel( phys::JointAngles::fromRad( q0_model, sols[k].q1, sols[k].q2 ) );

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

      Vector3 resulting_foot = forward( candidate.q );

      candidate.position_error = resulting_foot.distTo( foot );
      candidate.move_distance = LegTransmission::actuatorMoveDistance( candidate.q, preferred_q );

      // k == 0 — q2a, knee backward
      // k == 1 — q2b, knee forward
      if ( isBetterInsideBranch( candidate, best_branch[k] ) )
        best_branch[k] = candidate;
    }
  }

  int const preferred_index = (config.preferred_knee == KneeBend::BACKWARD) ? 0 : 1;

  Candidate const& preferred   = best_branch[     preferred_index ];
  Candidate const& alternative = best_branch[ 1 - preferred_index ];

  // The knee stays on its side: no solution on the preferred branch means "unreachable", never "flip the knee".
  if ( !config.allow_knee_branch_switch )
  {
    // A fully straight leg belongs to both branches, but solvePlanarIK_BothBranches() reports it once, as branch 0.
    Candidate const* selected = preferred.valid ? &preferred
      : ( alternative.valid && std::fabs( alternative.q.q2 ) < 1e-5 ) ? &alternative
      : nullptr;
    if ( !selected )
      return false;

    out_q = selected->q;
    return true;
  }

  if ( !preferred.valid && !alternative.valid )
    return false;

  Candidate const* selected = nullptr;

  if ( !preferred.valid ) // There is no preferred-branch solution at all
    selected = &alternative;
  else
  if ( !alternative.valid )
    selected = &preferred;
  else
  if ( preferred.exactly_reachable != alternative.exactly_reachable )
  {
    // An exact solution takes precedence over a solution constrained by limits
    selected = preferred.exactly_reachable
        ? &preferred
        : &alternative;
  } else
  {
    // By default, we select the preferred knee bend
    selected = &preferred;

    // For an unreachable goal, we allow the other branch to win if it is significantly closer to the goal
    if ( !preferred.exactly_reachable
       && alternative.position_error + branch_position_advantage_m < preferred.position_error )
    {
      selected = &alternative;
    } else
    // We also allow the other branch to win if it requires significantly less actuator movement
    if ( alternative.move_distance + branch_move_advantage_rad < preferred.move_distance )
      selected = &alternative;
  }

  out_q = selected->q;
  return true;
}

Vector3 LegKinematics::keepKneeBent( Vector3 const& foot, Real min_front_rad, Real min_back_rad, Real soft_rad ) const
{
  if ( min_front_rad <= REAL_ZERO && min_back_rad <= REAL_ZERO )
    return foot;

  // As in inverse(): the foot in the plane of the hip.
  const Real x_plane = foot.x - hip_offset.x;
  const Real py      = hip_offset.y;
  const Real pz2     = sqr( foot.y ) + sqr( foot.z ) - sqr( py );

  if ( pz2 <= REAL_ZERO )
    return foot;

  // Of the two pz branches, the one with the smaller abduction angle - the leg as it is, not turned over.
  const Real ang_world = std::atan2( foot.y, foot.z );
  Real pz = std::sqrt( pz2 );
  Real q0 = normalizeAnglePi( std::atan2( py, pz ) - ang_world );
  {
    const Real q0_other = normalizeAnglePi( std::atan2( py, -pz ) - ang_world );
    if ( std::fabs( q0_other ) < std::fabs( q0 ) )
    {
      pz = -pz;
      q0 = q0_other;
    }
  }

  const Real z_plane = hip_offset.z - pz;
  const Real d       = std::sqrt( sqr( x_plane ) + sqr( z_plane ) );

  // The leg's tilt: 0 = the foot straight under the hip, < 0 = behind it. The back minimum takes over over the first 10 deg.
  const Real tilt_back = -std::atan2( x_plane, z_plane );
  Real       u         = tilt_back / DEG2RAD( Real( 10 ) );
  applyMin( u, REAL_ZERO );
  applyMax( u, REAL_ONE );
  const Real min_bend_rad = lerpNumber( min_front_rad, min_back_rad, u * u * ( Real( 3 ) - Real( 2 ) * u ) );

  if ( min_bend_rad <= REAL_ZERO )
    return foot;

  auto legLength = [this]( Real bend ) { return std::sqrt( sqr( thigh_len ) + sqr( shin_len ) + Real( 2 ) * thigh_len * shin_len * std::cos( bend ) ); };

  const Real d_soft = legLength( min_bend_rad + soft_rad ); // compression starts here
  const Real d_max  = legLength( min_bend_rad );            // ... and approaches this
  const Real w      = d_max - d_soft;

  if ( d <= d_soft || w <= EPSILON || d <= EPSILON )
    return foot;

  const Real d_new = d_soft + w * std::tanh( ( d - d_soft ) / w );
  const Real k     = d_new / d;

  // Back to 3D with the same abduction angle: inverse() has atan2( y, z ) = atan2( py, pz ) - q0, so (y, z) is (py, pz) turned by -q0.
  const Real x_new  = hip_offset.x + x_plane * k;
  const Real pz_new = hip_offset.z - z_plane * k;
  const Real c = std::cos( q0 ), s = std::sin( q0 );

  return Vector3( x_new, c * py - s * pz_new, s * py + c * pz_new );
}

int LegKinematics::solvePlanarIK_BothBranches(
  Real x,
  Real z,
  Real L2,
  Real L3,
  PlanarIKSolution out_solutions[2]
) const
{
  const Real eps = 1e-9f;

  Real d2 = sqr( x ) + sqr( z );
  Real d = std::sqrt( d2 );

  if ( d > L2 + L3 + eps ) return 0;
  if ( d < std::fabs( L2 - L3 ) - eps ) return 0;

  Real c2 = (d2 - sqr(L2) - sqr(L3)) / (2.0 * L2 * L3);
  toRange( c2, -REAL_ONE, REAL_ONE );

  Real q2a =  std::acos( c2 );
  Real q2b = -std::acos( c2 );

  int count = 0;

  auto addSolution = [&]( Real q2 )
    {
      Real alpha = std::atan2( x, z );
      Real beta  = std::atan2( L3 * std::sin( q2 ), L2 + L3 * std::cos( q2 ) );

      PlanarIKSolution s;

      // alpha and beta are both atan2 results, so their difference reaches +-2*pi.
      // The planar FK uses q1 only through sin/cos, so wrapping into (-pi, pi] gives the SAME foot point
      // but the canonical representative - the one the joint limits and the actuator metric a2 = q1 + q2 are written for.
      // Without this, a solution could be rejected by isInsideLimits(), or clamped to a completely different pose, purely because it came out as q1 + 2*pi.
      s.q1 = normalizeAnglePi( alpha - beta );
      s.q2 = q2; // = +-acos(c2), already inside [-pi, pi]

      out_solutions[count++] = s;
    };

  addSolution( q2a );

  // If it is almost the same branch (for example, an almost completely straightened leg), we do not duplicate the second one.
  if ( std::fabs( q2b - q2a ) > 1e-6 )
    addSolution( q2b );

  return count;
}

bool LegKinematics::isInsideLimits( phys::JointAngles const& q ) const
{
  return
    lim0.insideLimits( q.q0 ) &&
    lim1.insideLimits( q.q1 ) &&
    lim2.insideLimits( q.q2 );
}

Real LegKinematics::calcAnglesError( phys::JointAngles const& q ) const
{
  return
    lim0.angleError( q.q0 ) +
    lim1.angleError( q.q1 ) +
    lim2.angleError( q.q2 );
}

void LegKinematics::clampToLimits( phys::JointAngles& q ) const
{
  toRange( q.q0, lim0.min_angle_rad, lim0.max_angle_rad );
  toRange( q.q1, lim1.min_angle_rad, lim1.max_angle_rad );
  toRange( q.q2, lim2.min_angle_rad, lim2.max_angle_rad );
}

