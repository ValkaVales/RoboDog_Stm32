#pragma once

#include "Motor/Gim6010/gim6010.h"


class ThreeMotorsTest
{
private:
  MyCan& can_motors;

  Gim6010 motor0;
  Gim6010 motor1;
  Gim6010 motor2;

public:
  ThreeMotorsTest(
      MyCan& can_motors
    , int motor1_node_id
    , int motor2_node_id
    , int motor3_node_id
    );

  void runTests0_zeroPosition();
  void runTests();
  void runTests2();

private:
  void setTwoMotorsAnglesDeg( float q1, float q2 );

};

