#include "bench_tests.h"
#include "../app_config.h"
#include "Dbg/dbg.h"
#include "TestMotors/test_motors_config.h"
#include "TestMotors/one_motor_test.h"
#include "TestMotors/joint_sweep_test.h"


#include "Motor/ODrive/motor_state.h" // rx_frames_by_bus
#include "Motor/ODrive/odrive_enums.h" // odriveCanId()


#if APP_CAN_DIAGNOSTICS_ONLY
// Reading PSR resets LEC to 7, so it is read exactly once.
static void dumpFdcan( char const* name, FDCAN_HandleTypeDef& h, GPIO_TypeDef* rx_port, u16 rx_pin )
{
  FDCAN_GlobalTypeDef* f = h.Instance;
  const u32 cccr = f->CCCR, psr = f->PSR, ecr = f->ECR, rxf0s = f->RXF0S, ir = f->IR;

  // Does the transceiver ever pull RX low (dominant)?
  u32 low = 0, total = 0;
  const u32 t0 = HAL_GetTick();
  while ( HAL_GetTick() - t0 < 100 )
  {
    if ( (rx_port->IDR & rx_pin) == 0 )
      ++low;
    ++total;
  }

  logg( "%s  INIT %lu  ACT %lu  LEC %lu  EP %lu  BO %lu  TEC %lu  REC %lu  fifo0 %lu  RF0N %lu  IE %08lX  ILE %lu  rx_low %lu/%lu",
        name, cccr & 1u,
        (psr >> 3) & 3u,   // 0 sync, 1 idle, 2 receiving, 3 transmitting
        psr & 7u,          // 0 ok, 1 stuff, 2 form, 3 ACK, 4 bit1, 5 bit0, 6 CRC, 7 no change
        (psr >> 5) & 1u, (psr >> 7) & 1u,
        ecr & 0xFFu, (ecr >> 8) & 0x7Fu,
        rxf0s & 0x7Fu, ir & 1u, f->IE, f->ILE, low, total );
}

// Motors untouched: only a read-only remote frame ("get bus voltage/current") to node 2 on each bus.
static void runCanDiagnosticsForever( MyCan& can_front, MyCan& can_rear )
{
  logg( "---- CAN diagnostics (APP_CAN_DIAGNOSTICS_ONLY) - the robot will NOT start" );

  while ( true )
  {
    can_rear .send( odriveCanId( 2, (u8)ODriveCommand::GET_BUS_VOLTAGE_CURRENT ), nullptr, 0, true );
    can_front.send( odriveCanId( 2, (u8)ODriveCommand::GET_BUS_VOLTAGE_CURRENT ), nullptr, 0, true );
    HAL_Delay( 500 );

    logg( "rx frames: FDCAN1 %lu   FDCAN2 %lu", rx_frames_by_bus[0], rx_frames_by_bus[1] );
    // Front = FDCAN1 (RX on PA11), rear = FDCAN2 (RX on PB5) - see main.c: initApp( ..., &hfdcan1, &hfdcan2, ... ) and fdcan.c.
    // The names and the RX pins used to be swapped: each line showed one bus's registers under the other's name.
    dumpFdcan( "FDCAN1 front", *can_front.getHandle(), GPIOA, GPIO_PIN_11 );
    dumpFdcan( "FDCAN2 rear ", *can_rear .getHandle(), GPIOB, GPIO_PIN_5  );
  }
}
#endif


bool runBenchTestsBeforeRobot( MyCan& can_front, MyCan& can_rear, MyGraphics& gr, RobotDogConfig const& config )
{
  (void)can_front; (void)can_rear; (void)gr; (void)config; // every block below is optional

#ifdef USE_GRAPHICS_TESTS
  gr.runAllSpeedTests();
#endif

#if APP_CAN_DIAGNOSTICS_ONLY
  runCanDiagnosticsForever( can_front, can_rear );
  return false; // never reached
#endif

#ifdef ONE_MOTOR_TEST
  {
    OneMotorTest test( ONE_MOTOR_TEST_FRONT_BUS ? can_front : can_rear, ONE_MOTOR_TEST_NODE_ID, config );
    test.run( ONE_MOTOR_TEST_ANGLE_DEG );
    return false; // a drive on the bench: there is no robot to start
  }
#endif

  return true;
}

bool runBenchTestsAfterInit( RobotDog& robot, OperatorUI& ui )
{
  (void)robot; (void)ui;

#ifdef JOINT_SWEEP_TEST
  ui.setStatusOverride( "joint sweep: legs in air!" );

  JointSweepTest test( robot, ui );
  const bool ok = test.run();

  ui.setStatusOverride( "" );
  return ok;
#else
  return true;
#endif
}
