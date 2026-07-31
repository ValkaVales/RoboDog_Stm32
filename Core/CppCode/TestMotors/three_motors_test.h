#pragma once

#include "Motor/Gim6010/gim6010.h"
#include "RobotDog/robot_dog_config.h"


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

  void runTests0_zeroPosition();
  void runTests();
  void runTests2();

private:
  void setTwoMotorsAnglesDeg( Real q1, Real q2 );

};

