#pragma once

#include "Motor/Gim6010/gim6010.h"
#include "RobotDog/robot_dog_config.h"
#include "test_motors_config.h"


#ifdef TWO_LEGS_TEST

class TwoLegsTest
{
private:
  MyCan& can_motors;

  //
  Gim6010 motor0;
  Gim6010 motor1;
  Gim6010 motor2;
  Gim6010 motor3;
  Gim6010 motor4;
  Gim6010 motor5;

public:
  TwoLegsTest(
      MyCan& can_motors
    , int motor0_node_id
    , int motor2_node_id
    , int motor3_node_id

    , int motor1_node_id
    , int motor4_node_id
    , int motor5_node_id

    , RobotDogConfig const& config
    );

  void runTests0_zeroPosition ( bool use_abduction = true );
  void runTests               ( bool use_abduction = true );
  void runTests2              ( bool use_abduction = true );

private:
  void setHipKneeMotorsAnglesDeg1( Real q1, Real q2 );
  void setHipKneeMotorsAnglesDeg2( Real q1, Real q2 );

  void waitForHipsKnees();
};

#endif // TWO_LEGS_TEST
