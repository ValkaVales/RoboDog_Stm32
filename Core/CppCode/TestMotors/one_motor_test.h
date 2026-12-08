#pragma once

#include "Motor/ODrive/odrive_axis.h"
#include "RobotDog/robot_dog_config.h"


// One drive on the bench, not in a leg (see test_motors_config.h): arm, turn to an angle, hold, release.
class OneMotorTest
{
private:
  int     node_id;
  ODriveAxis motor;

public:
  OneMotorTest( MyCan& can, int node_id, RobotDogConfig const& config );

  // false = some step failed (logged); the drive is released either way.
  bool run( float angle_deg );
};
