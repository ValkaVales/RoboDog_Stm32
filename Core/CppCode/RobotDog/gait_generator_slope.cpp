#include "gait_generator.h"
#include <zygo/core/assert.h>
#include <zygo/math/common/scalar.h>
#include <math.h>
#include <cmath>


// Everything above this point computes the foot target in a frame attached to the GROUND:
// x along the walking direction, z along the surface normal.
// 
// On level ground that frame IS the body frame.
// On a slope the two differ, and this function is the whole difference.
//
// Two effects, both exact geometry rather than tuning:
//
// 1. UPHILL SHIFT. The static stability of a crawl comes from the centre of mass projecting, ALONG GRAVITY, inside the triangle of the three supporting feet.
//    On a slope that projection slides downhill by h * tan(alpha), where h is the CoM height above the foot plane.
//    With the feet under the hips the centre of the foot rectangle lies exactly on its diagonal - zero margin by construction - 
//    so the only margin a crawl has is its lateral sway, +-5 cm here.
//    At 9 degrees the slide is 3.8 cm, three quarters of that, which is precisely where the hand-tuned gait was measured to stop working.
//    Shifting the body UPHILL by the same h * tan(alpha) cancels the slide exactly. In the body frame that means moving every foot target downhill.
//
// 2. BODY ATTITUDE. The body follows the surface by a fraction k of its angle.
//    The feet stay on the surface, so if the body is rotated by (k - 1) * alpha relative to the ground frame, the foot targets must be rotated the other way -
//    about the BODY CENTRE, which is why the leg origins are needed.
//    For k = 1 this is the identity: body parallel, legs in the middle of their range.
//
// Height is untouched: body_height is measured along the ground frame's z, i.e. along the surface normal, which is the right thing without any extra work.
Vector3 GaitGenerator::applySlope( DogLegId leg_id, Vector3 const& target ) const
{
  if ( !slope.enabled )
    return target;

  const Real EPS_RAD = 1e-4f;

  if ( std::fabs( terrain_pitch ) < EPS_RAD && std::fabs( terrain_roll ) < EPS_RAD )
    return target;

  Vector3 p = target;

  // --- 1. uphill shift, in the ground frame ---
  Real shift_x = slope.com_shift_gain * slope.com_height_m * std::tan( terrain_pitch );
  Real shift_y = slope.com_shift_gain * slope.com_height_m * std::tan( terrain_roll  );

  if ( shift_x >  slope.max_shift_m ) shift_x =  slope.max_shift_m;
  if ( shift_x < -slope.max_shift_m ) shift_x = -slope.max_shift_m;
  if ( shift_y >  slope.max_shift_m ) shift_y =  slope.max_shift_m;
  if ( shift_y < -slope.max_shift_m ) shift_y = -slope.max_shift_m;

  p.x -= shift_x; // body goes uphill  =>  feet go downhill in the body frame
  p.y -= shift_y;

  // --- 2. body attitude relative to the ground frame ---
  if ( !has_leg_origins )
    return p;

  const Real k_pitch = ( terrain_pitch >= REAL_ZERO ) ? slope.body_parallel_coeff_up : slope.body_parallel_coeff_down;
  const Real k_roll  = slope.body_parallel_coeff_down; // sideways: no "uphill/downhill", use the gentler one

  // Angle of the body relative to the ground frame. Zero when fully parallel.
  const Real rel_pitch = ( k_pitch - REAL_ONE ) * terrain_pitch;
  const Real rel_roll  = ( k_roll  - REAL_ONE ) * terrain_roll;

  if ( std::fabs( rel_pitch ) < EPS_RAD && std::fabs( rel_roll ) < EPS_RAD )
    return p;

  // Foot in the body frame, relative to the body centre.
  Vector3 const& origin = leg_origins_m[ static_cast<int>( leg_id ) ];
  Vector3 q = origin + p;

  // The body is pitched nose-up by rel_pitch relative to the ground frame. Points fixed to the
  // ground therefore appear in the body frame rotated nose-DOWN by the same angle: about +Y by
  // -rel_pitch... with x forward, y left, z up, a positive rotation about +Y tips x towards -z,
  // i.e. nose DOWN. So rotating ground points by +rel_pitch about +Y expresses "body nose-up".
  {
    const Real c = std::cos( rel_pitch );
    const Real sn = std::sin( rel_pitch );
    const Real x = q.x, z = q.z;
    q.x =  c * x + sn * z;
    q.z = -sn * x + c * z;
  }

  // Roll: positive rel_roll = body's left side up relative to the ground frame.
  // A positive rotation about +X takes y towards +z (left side up); ground points then appear
  // rotated the opposite way.
  {
    const Real c = std::cos( rel_roll );
    const Real sn = std::sin( rel_roll );
    const Real y = q.y, z = q.z;
    q.y =  c * y - sn * z;
    q.z =  sn * y + c * z;
  }

  return q - origin;
}

