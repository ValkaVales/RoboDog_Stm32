#pragma once

#include "Display/MyGraphics/my_graphics.h"
#include "Connection/MyCan/my_can.h"
#include "RobotDog/robot_dog_config.h"


// Everything that runs INSTEAD of / BEFORE the robot on the bench. Chosen in app_config.h and TestMotors/test_motors_config.h;
// with everything off this is a no-op and the robot starts as usual.
//
// Returns false when the robot must NOT start afterwards (a diagnostic that took over the board).
bool runBenchTestsBeforeRobot( MyCan& can_front, MyCan& can_rear, MyGraphics& gr, RobotDogConfig const& config );
