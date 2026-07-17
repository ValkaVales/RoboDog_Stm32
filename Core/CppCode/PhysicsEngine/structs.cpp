#include "structs.h"
#include <zygo/math/common/scalar.h>
#include <zygo/math/common/angle.h>
#include <Dbg/dbg.h>


// --------------------------------------------------------------------------------- JointLimits
JointLimits::JointLimits()
  : min_angle_rad ( -PI )
  , max_angle_rad (  PI )
{
}

JointLimits::JointLimits( Real min_angle_deg, Real max_angle_deg )
  : min_angle_rad ( DEG2RAD( min_angle_deg ) )
  , max_angle_rad ( DEG2RAD( max_angle_deg ) )
{
  MyAssert( isGreater( max_angle_rad, min_angle_rad ) );
  MyAssert( checkAngle180( min_angle_rad ) ); // angle >= -PI && angle <= PI
  MyAssert( checkAngle180( max_angle_rad ) ); // angle >= -PI && angle <= PI
}

bool JointLimits::insideLimits( Real angle ) const
{
  return
       ge( angle, min_angle_rad )   // greater or equal
    && le( angle, max_angle_rad );  // less or equal
}

Real JointLimits::angleError( Real angle ) const
{
  if ( insideLimits( angle ) )
    return 0.0f;

  Real d1 = angleDistance( min_angle_rad, angle );
  Real d2 = angleDistance( max_angle_rad, angle );

  return min2( d1, d2 );
}

Real JointLimits::minAngleDeg() const
{
  return RAD2DEG( min_angle_rad );
}

Real JointLimits::maxAngleDeg() const
{
  return RAD2DEG( max_angle_rad );
}

// --------------------------------------------------------------------------------- JointAngles
JointAngles::JointAngles()
  : q0 ( 0.0f )
  , q1 ( 0.0f )
  , q2 ( 0.0f )
{
}

JointAngles::JointAngles( Real q0_deg, Real q1_deg, Real q2_deg )
  : q0 ( DEG2RAD( q0_deg ) )
  , q1 ( DEG2RAD( q1_deg ) )
  , q2 ( DEG2RAD( q2_deg ) )
{
  MyAssert( checkAngle180( q0 ) );
  MyAssert( checkAngle180( q1 ) );
  MyAssert( checkAngle180( q2 ) );
}

