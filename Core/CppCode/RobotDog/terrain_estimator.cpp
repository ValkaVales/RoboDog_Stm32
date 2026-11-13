#include "terrain_estimator.h"
#include <cmath>

using namespace zygo;


TerrainEstimator::TerrainEstimator()
{
  reset();
}

void TerrainEstimator::reset()
{
  count = 0;
  head  = 0;

  for ( int i = 0; i < 4; ++i )
    prev_contact[i] = false;

  grad_x  = REAL_ZERO;
  grad_y  = REAL_ZERO;
  has_fit = false;
}

void TerrainEstimator::addPoint( Vector3 const& p )
{
  points[head] = p;
  head = ( head + 1 ) % MAX_POINTS;

  if ( count < MAX_POINTS )
    ++count;
}

void TerrainEstimator::update( Vector3 const feet[4], bool const contact[4] )
{
  bool changed = false;

  for ( int i = 0; i < 4; ++i )
  {
    if ( contact[i] && !prev_contact[i] )
    {
      addPoint( feet[i] );
      changed = true;
    }

    prev_contact[i] = contact[i];
  }

  if ( changed )
    fitPlane();
}

// Least squares for z = a x + b y + c, with the points centred first so the 2x2 system is well
// conditioned regardless of where in the world the robot happens to be.
bool TerrainEstimator::fitPlane()
{
  if ( count < 3 )
    return false;

  Real mx = REAL_ZERO, my = REAL_ZERO, mz = REAL_ZERO;

  for ( int i = 0; i < count; ++i )
  {
    mx += points[i].x;
    my += points[i].y;
    mz += points[i].z;
  }

  const Real inv_n = REAL_ONE / (Real)count;
  mx *= inv_n;
  my *= inv_n;
  mz *= inv_n;

  Real sxx = REAL_ZERO, sxy = REAL_ZERO, syy = REAL_ZERO, sxz = REAL_ZERO, syz = REAL_ZERO;

  for ( int i = 0; i < count; ++i )
  {
    const Real dx = points[i].x - mx;
    const Real dy = points[i].y - my;
    const Real dz = points[i].z - mz;

    sxx += dx * dx;
    sxy += dx * dy;
    syy += dy * dy;
    sxz += dx * dz;
    syz += dy * dz;
  }

  const Real det = sxx * syy - sxy * sxy;

  // Collinear points (all four feet in a line never happens, but three of them after a reset can).
  if ( std::fabs( det ) < (Real)1e-6 )
    return false;

  grad_x  = ( sxz * syy - syz * sxy ) / det;
  grad_y  = ( syz * sxx - sxz * sxy ) / det;
  has_fit = true;

  return true;
}

bool TerrainEstimator::slopeInBodyFrame( Vector3 const& forward_xy, Real& pitch, Real& roll ) const
{
  if ( !has_fit )
  {
    pitch = REAL_ZERO;
    roll  = REAL_ZERO;
    return false;
  }

  Real fx = forward_xy.x;
  Real fy = forward_xy.y;

  const Real len = std::sqrt( fx * fx + fy * fy );

  if ( len < (Real)1e-6 )
  {
    fx = REAL_ONE;
    fy = REAL_ZERO;
  }
  else
  {
    fx /= len;
    fy /= len;
  }

  // left = forward rotated +90 degrees about Z
  const Real lx = -fy;
  const Real ly =  fx;

  pitch = std::atan( grad_x * fx + grad_y * fy );
  roll  = std::atan( grad_x * lx + grad_y * ly );

  return true;
}
