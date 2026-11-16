#pragma once

#include "Display/MyGraphics/my_graphics.h"
#include "Connection/MyCan/my_can.h"
#include "RobotDog/robot_dog.h"
#include "App/OperatorUI/operator_ui.h"


// Everything that runs on the bench INSTEAD of the robot or around its start. Chosen in app_config.h and
// TestMotors/test_motors_config.h; with everything off both calls do nothing and the robot starts as usual.

// Before RobotDog::init(): nothing is armed yet. CAN diagnostics, the graphics speed tests, the one-drive test.
// Returns false when the robot must NOT start afterwards (a test that took over the board).
bool runBenchTestsBeforeRobot( MyCan& can_front, MyCan& can_rear, MyGraphics& gr, RobotDogConfig const& config );

// After a successful RobotDog::init(), before the control loop: the legs are armed and at the stand pose. The joint sweep.
// Returns false when the test stopped the robot (it is disarmed and faulted, RobotDog::lastError() says why).
bool runBenchTestsAfterInit( RobotDog& robot, OperatorUI& ui );
