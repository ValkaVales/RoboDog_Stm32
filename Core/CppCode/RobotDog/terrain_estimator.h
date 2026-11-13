#pragma once

// Estimates the local ground plane from where the feet have actually touched down.
//
// The robot has no sensor that looks at the ground. But every touchdown IS a measurement of the ground:
// forward kinematics from the joint encoders gives the foot in the body frame, the IMU gives the body's attitude,
// and together they place the foot in a gravity-aligned frame.
// Keep the last few of those points, fit a plane, and the plane's gradient is the slope - with nothing added to the robot beyond what it already carries.
//
// The frame the points live in only has to be consistent over the last ~2 seconds.
// On a real robot that is body yaw integrated from the gyro plus leg odometry; in the simulator it is the world frame.
// A slow drift in either is harmless because old points age out.
//
// Points are added on the RISING EDGE of the contact flag, so a foot standing still for a whole stance phase contributes one point, not fifty identical ones.

#include <zygo/core/types.h>
#include <zygo/math/vector/vec3.h>


class TerrainEstimator
{
public:
  static const int MAX_POINTS = 8;

private:
  zygo::Vector3 points[MAX_POINTS];
  int count;
  int head;

  bool prev_contact[4];

  // last successful fit, kept so a momentary shortage of points does not snap the slope to zero
  zygo::Real grad_x;
  zygo::Real grad_y;
  bool has_fit;

public:
  TerrainEstimator();

  void reset();

  // feet    - foot positions in the reference frame, indexed by DogLegId
  // contact - the contact flags AS THE CONTROLLER SEES THEM, noise included
  void update( zygo::Vector3 const feet[4], bool const contact[4] );

  inline int pointsCount() const { return count; }
  inline bool hasFit()     const { return has_fit; }

  // Gradient of the fitted plane z = grad_x * x + grad_y * y + c, in the reference frame.
  inline zygo::Real gradX() const { return grad_x; }
  inline zygo::Real gradY() const { return grad_y; }

  // Slope angles in the body's yaw frame.
  //   forward_xy - the body's heading projected onto the horizontal plane (need not be unit length)
  //   pitch      - positive = uphill ahead
  //   roll       - positive = ground rises to the left
  bool slopeInBodyFrame( zygo::Vector3 const& forward_xy, zygo::Real& pitch, zygo::Real& roll ) const;

private:
  void addPoint( zygo::Vector3 const& p );
  bool fitPlane();
};
