#pragma once

#include "robot_dog_config.h"
#include "robot_dog_leg.h"
#include "gait_generator.h"
#include "simple_jump.h"
#include "slow_squat.h"
#include <array>

using namespace zygo;


// Per-leg actuator wiring. LegActuators::Setup is platform-specific:
// ready-made sim motor controllers on PC, CAN bus / node ids / angle addons on stm32.
struct RobotDogSetup
{
  LegActuators::Setup leg_fl; // front-left
  LegActuators::Setup leg_fr; // front-right
  LegActuators::Setup leg_rl; // rear-left
  LegActuators::Setup leg_rr; // rear-right
};


// Pure controller: gaits, IK, jumps. Knows NOTHING about the physics world or the CAN bus - all of that is hidden behind LegActuators.
// On PC it is owned by RobotDogSim (which also builds the simulated plant), on stm32 it is created directly (see robot_dog_wiring_example.cpp).
class RobotDog
{
private:
  RobotDogConfig config; // must stay before the legs: they are initialized from it

  GaitGenerator gait;

  RobotMovingMode moving_mode;

  RobotDog_Leg leg_fl; // front-left
  RobotDog_Leg leg_fr; // front-right
  RobotDog_Leg leg_rl; // rear-left
  RobotDog_Leg leg_rr; // rear-right

  std::array<RobotDog_Leg*, LEGS_COUNT> legs; // fl, fr, rl, rr - for the startup phases, which run across all legs

  SimpleJumpController simple_jump_controller;
  SlowSquatController  slow_squat_controller;

#if defined(DOG_PLATFORM_STM32)
  // Motor currents sampled at the bottom of every squat (see sampleSquatCurrents()).
  bool squat_iq_pending    = false;
  u32  squat_iq_request_ms = 0;
#endif

  bool is_faulted;
  double dt_sum_s;

public:
  RobotDog( RobotDogSetup const& setup, RobotDogConfig const& config, RobotMovingMode moving_mode );
  ~RobotDog();

  bool init();

  RobotMovingMode movingMode() const { return moving_mode; }
  void setMovingMode( RobotMovingMode mode );
  RobotDogConfig const& cfg() const { return config; }

  GaitGenerator      & gaitGenerator()       { return gait; }
  GaitGenerator const& gaitGenerator() const { return gait; }

  RobotDog_Leg      & legFL()       { return leg_fl; }
  RobotDog_Leg      & legFR()       { return leg_fr; }
  RobotDog_Leg      & legRL()       { return leg_rl; }
  RobotDog_Leg      & legRR()       { return leg_rr; }

  RobotDog_Leg const& legFL() const { return leg_fl; }
  RobotDog_Leg const& legFR() const { return leg_fr; }
  RobotDog_Leg const& legRL() const { return leg_rl; }
  RobotDog_Leg const& legRR() const { return leg_rr; }

  void setGaitType( DogGaitType type );
  void setGaitParams( GaitParams const& params ); // smooth transition to arbitrary params

  // dt is used only by the simulated motors; on stm32 you may pass 0.
  bool updateController( Real dt );

  void disarmAllLegs();

private:
#if defined(DOG_PLATFORM_STM32)
  // Ramps every active leg from its current pose to config.startup_stand_foot_m, all legs together, then waits for every motor.
  bool moveAllLegsToStand();
#endif

  // Logs what failed and on which leg ("-" = not leg-specific), disarms everything, latches the fault. Start-up and run time alike.
  bool fail( char const* what, char const* leg_name );

  bool initSimpleJump();
  bool initSlowSquat();

#if defined(DOG_PLATFORM_STM32)
  void sampleSquatCurrents();
#endif

  static double myGlobalTime(); // real global time in seconds
  double dtSum() const; // sim time in seconds (sum of all dt's)
};
