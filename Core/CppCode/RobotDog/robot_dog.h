#pragma once

#include "robot_dog_leg.h"
#include "gait_generator.h"
#include "simple_jump.h"

enum class RobotMovingMode
{
  GOAL_POINTS,
  PHASE_BASED_PARAMETRIC,
  SIMPLE_JUMPING,
};


class RobotDog
{
private:
  GaitGenerator gait;

  RobotMovingMode moving_mode;

  RobotDog_Leg leg_fl; // front-left
  //RobotDog_Leg leg_fr; // front-right
  //RobotDog_Leg leg_rl; // rear-left
  //RobotDog_Leg leg_rr; // rear-right

  SimpleJumpController simple_jump_controller;

public:
  RobotDog( MyCan& can_motors_forward, MyCan& can_motors_backward );
  ~RobotDog();

  void init();

  void setGaitType( DogGaitType type );

  void updateController();

private:
  void initSimpleJump();

  static double myGlobalTime(); // in seconds
};

