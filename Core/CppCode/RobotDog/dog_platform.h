#pragma once

#include "Config/dog_platform_config.h"

// The ONLY place where the robot-dog code branches by platform.
//
// Exactly one of these must be defined in the project settings:
//   DOG_PLATFORM_PC     - desktop simulation (zygo::phys + MotorJointController)
//   DOG_PLATFORM_STM32  - real robot (GIM6010 motors over CAN)

#if !defined(DOG_PLATFORM_PC) && !defined(DOG_PLATFORM_STM32)
  #error "Define DOG_PLATFORM_PC or DOG_PLATFORM_STM32 in the project settings"
#endif

#if defined(DOG_PLATFORM_PC) && defined(DOG_PLATFORM_STM32)
  #error "DOG_PLATFORM_PC and DOG_PLATFORM_STM32 are mutually exclusive"
#endif


// ----------------------------------------------------------------- logging
#if defined(DOG_PLATFORM_PC)

  #include <stdio.h>
  #include <zygo/core/assert.h>
  #define DOG_LOG( fmt, ... )     printf( fmt "\r\n", ##__VA_ARGS__ )
  #define DOG_LOG_ERR( fmt, ... ) printf( "ERROR:  " fmt "\r\n", ##__VA_ARGS__ )
  #define DOG_ASSERT( expr )      ZgAssert( expr )

#else // DOG_PLATFORM_STM32

  #include <Dbg/dbg.h>
  #define DOG_LOG( fmt, ... )     logg  ( fmt, ##__VA_ARGS__ )
  #define DOG_LOG_ERR( fmt, ... ) logErr( fmt, ##__VA_ARGS__ )
  #define DOG_ASSERT( expr )      MyAssert( expr )

#endif


// ----------------------------------------------------------------- time and delays
// Monotonic time since app start: sim time on PC, HAL_GetTick() on stm32.
double dogTimeSeconds();

// Hard delay. On stm32 - HAL_Delay(); on PC - a NO-OP, because the physics
// simulation must keep stepping and a blocking sleep makes no sense there.
void dogDelayMs( unsigned ms );


// ----------------------------------------------------------------- leg actuators
// Each platform provides its own LegActuators implementation with the SAME
// duck-typed interface (see leg_actuators_sim.h / leg_actuators_gim.h):
//
//   struct Setup;                                    // platform-specific wiring
//   using Motor = ...;                               // MotorJointController / ODriveAxis
//
//   LegActuators*( Setup const& setup, RobotDogConfig const& config, LegJointConfigs const& joints );
//     - Setup carries only the WIRING (sim motor pointers / CAN ids, addons, inversion);
//       physical actuator parameters come from the config, joint limits from the leg's own
//       LegJointConfigs (RobotDogConfig::legJoints), which is a temporary: copy it, do not keep a reference
//
//   bool isEnabled() const;                          // false for inactive/fake hardware legs
//
//   Start-up differs per platform - see RobotDog::init():
//     stm32: staged across all legs - resetHipKnee / resetAbduction / startAbductionIndexSearch /
//            prepareForClosedLoop / requestClosedLoop / confirmHold, and keepTargetsAlive() every tick;
//     sim:   moveToJointAnglesSlowly() per leg.
//   void update( Real dt );                          // per-tick motor simulation; no-op on hw
//
//   bool readJointAnglesRad( phys::JointAngles& q ); // false if encoder data is stale (never in sim)
//   bool setJointAnglesRad ( phys::JointAngles const& q );
//   bool lastCommandedJointAnglesRad( phys::JointAngles& q ) const; // false until anything has been commanded
//
//   void setTorqueFeedForwardNm( LegActuatorTorques const& tau ); // gravity feed-forward, actuator frame, N*m at the output;
//                                                                 // stored and sent with the targets on hw, stored only in sim
//   bool readDriveTorquesNm( LegActuatorTorques& tau, u32 max_age_ms ) const;
//                                                    // what the drives produce now, N*m at the output; the sign per drive may be
//                                                    // either way round (hw: Iq * Kt, the drive's own sign; sim: the actuator frame)
//
//   bool waitForTargetAngles();                      // blocking on hw; immediate true in sim
//
//   Motor& abduction();  Motor& hip();  Motor& knee();

#if defined(DOG_PLATFORM_PC)
  #include "platform/leg_actuators_sim.h"
  using LegActuators = LegActuatorsSim;
#else
  #include "platform/leg_actuators_gim.h"
  using LegActuators = LegActuatorsGim;
#endif
