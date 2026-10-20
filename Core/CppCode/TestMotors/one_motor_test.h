#pragma once

#include "Motor/Gim6010/gim6010.h"
#include "RobotDog/robot_dog_config.h"
#include "test_motors_config.h"


#ifdef ONE_MOTOR_TEST

class OneMotorTest
{
private:
  MyCan& can_motors;
  Gim6010 motor;

public:
  OneMotorTest(
      MyCan& can_motors
    , int motor_node_id
    , RobotDogConfig const& config
    );

  void runTests0_zeroPosition();
  //void runTests();
  //void runTests2();

private:
  void setTwoMotorsAnglesDeg( Real q1, Real q2 );

};

#endif // ONE_MOTOR_TEST
