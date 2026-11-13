#pragma once

#include "RobotDog/robot_dog.h"


// The wiring of THIS robot: which CAN bus and node every drive sits on, its zero addon, its direction and its torque constant.
// Pure data - the place to edit after a recalibration or a drive swap, and nothing else lives here.
RobotDogSetup makeRobotWiring( MyCan& can_front, MyCan& can_rear );
