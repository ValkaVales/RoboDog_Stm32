#pragma once

#include "Motor/Gim6010/gim6010.h"
#include "RobotDog/robot_dog_config.h"
#include "test_motors_config.h"


#ifdef THREE_MOTORS_TEST

class ThreeMotorsTest
{
private:
  MyCan& can_motors;

  //
  Gim6010 motor0;
  Gim6010 motor1;
  Gim6010 motor2;

public:
  ThreeMotorsTest(
      MyCan& can_motors
    , int motor1_node_id
    , int motor2_node_id
    , int motor3_node_id
    , RobotDogConfig const& config
    );

  void runTests0_zeroPosition ( bool use_motor0 = true );
  void runTests               ( bool use_motor0 = true );
  void runTests2              ( bool use_motor0 = true );

private:
  void setTwoMotorsAnglesDeg( Real q1, Real q2 );

};

#endif // THREE_MOTORS_TEST
