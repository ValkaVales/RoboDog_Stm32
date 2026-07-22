// Example wiring for the stm32 build. Not compiled into the project by
// default - copy the relevant part into your startup code and adjust
// CAN buses / node ids / angle addons to the actual hardware.

#include "../robot_dog.h"


RobotDog* makeRobotDog( MyCan& can_motors_forward, MyCan& can_motors_backward )
{
  RobotDogSetup setup;

  // front-left: the only leg with real hardware for now
  setup.leg_fl.can            = &can_motors_forward;
  setup.leg_fl.motor0_node_id = 1;
  setup.leg_fl.motor1_node_id = 2;
  setup.leg_fl.motor2_node_id = 3;
  setup.leg_fl.motor0_angle_addon_deg =  15.0f;
  setup.leg_fl.motor1_angle_addon_deg =  83.0f;
  setup.leg_fl.motor2_angle_addon_deg = 119.0f;

  // no hardware yet: the legs exist in code but stay silent
  setup.leg_fr.can = &can_motors_forward;   setup.leg_fr.enabled = false;
  setup.leg_rl.can = &can_motors_backward;  setup.leg_rl.enabled = false;
  setup.leg_rr.can = &can_motors_backward;  setup.leg_rr.enabled = false;

  RobotDog* dog = new RobotDog( setup, RobotDogConfig(), RobotMovingMode::PHASE_BASED_PARAMETRIC );

  dog->init();

  return dog;
}

// In the main loop:
//
//   dog->updateController( dt ); // dt in seconds; on stm32 you may pass 0 -
//                                // it only drives the simulated motors on PC
