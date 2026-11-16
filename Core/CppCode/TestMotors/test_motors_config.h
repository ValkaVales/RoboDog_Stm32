#pragma once

// Bench tests. With nothing enabled here the robot simply starts.
//
// What used to be here and where it went:
//   "all legs to zero" (ThreeMotorsTest / TwoLegsTest::runTests0_zeroPosition)
//        -> the mode "Straight Legs" of the robot itself (the menu; or APP_INITIAL_MODE = RobotMovingMode::STRAIGHT_LEGS).
//           For one leg on the rig or a pair on a stand: APP_LEG_xx_ENABLED in App/app_config.h.
//   the joint sweeps (runTests, runTests2)
//        -> JOINT_SWEEP_TEST below, for whatever legs are enabled.
// Neither has drive data of its own any more: CAN ids, zero addons and directions come from App/robot_wiring.cpp,
// the limits from RobotDogConfig, and the drives are started by RobotDog::init() - index search, zero unwrapping and all.


// One drive ON THE BENCH - a spare one, not built into a leg: it is turned to an angle of its own zero, held there and released.
// Nothing is known about what it is attached to, so NOT for a drive in a leg: there the angle may be on the wrong side of a stop.
// Runs instead of the robot.
//#define ONE_MOTOR_TEST
#define ONE_MOTOR_TEST_FRONT_BUS   1        // 1 = FDCAN1 (the front legs' bus), 0 = FDCAN2 (the rear legs' bus)
#define ONE_MOTOR_TEST_NODE_ID     2
#define ONE_MOTOR_TEST_ANGLE_DEG   119.0f   // at the output shaft


// Every joint of the enabled legs through its range, one joint kind at a time (abduction, hip, knee), the others at zero.
// Runs right after the start-up, while the robot still hangs on its stand, and logs how far every joint ended from its target
// at each end of its range. ONLY WITH THE LEGS IN THE AIR. Any two buttons together stop it and release the drives.
// When it is done the robot is back at the stand pose and goes on as usual. The settings: JointSweepParams (joint_sweep_test.h).
//#define JOINT_SWEEP_TEST
