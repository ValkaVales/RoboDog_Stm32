#include "three_motors_test.h"
#include <Dbg/dbg.h>

const float MOTOR0_MAX_VELOCITY = 420;
const float MOTOR1_MAX_VELOCITY = 420; // 120 - nominal, 420 - max
const float MOTOR2_MAX_VELOCITY = 420;

const float MOTOR0_MAX_TORQUE = 20;
const float MOTOR1_MAX_TORQUE = 10;
const float MOTOR2_MAX_TORQUE = 10;


ThreeMotorsTest::ThreeMotorsTest(
      MyCan& can_motors
    , int motor1_node_id
    , int motor2_node_id
    , int motor3_node_id
  )
  : can_motors ( can_motors )

  , motor1( can_motors, motor1_node_id, MOTOR0_MAX_VELOCITY, MOTOR0_MAX_TORQUE, 9.0f,  15.0f )        // abduction
  , motor2( can_motors, motor2_node_id, MOTOR1_MAX_VELOCITY, MOTOR1_MAX_TORQUE, 8.0f,  83.0f )        // hip
  , motor3( can_motors, motor3_node_id, MOTOR2_MAX_VELOCITY, MOTOR2_MAX_TORQUE, 8.0f, 135.0f, true )  // knee
{
}

void ThreeMotorsTest::runTests()
{
  logg( "ThreeMotorsTest::runTests()" );

  motor1.reset();
  motor1.setLimitsDeg( 320.0f, 10.0f );
  motor1.calibrateEncoderIndex();
  motor1.setModePosition();
  motor1.setStateClosedLoop();

  //can_motors.delayWithCANlogs( 5000 );

  motor1.setModeVelocity();
  motor1.setVelocityDeg( 10.0f );

  can_motors.delayWithCANlogs( 2000 );
  motor1.setVelocityDeg( 0.0f );
  motor1.setModePosition();


  HomingConfig homing_config;
  homing_config.stop_angle_deg = -100.0f;
  homing_config.homing_dir     = -1.0f;
  //motor1.homeToHardStop( homing_config );
  //can_motors.delayWithCANlogs( 1000 );
  //motor1.setAngleDeg( 0 );

  //motor1.init();
  motor2.reset();
  motor2.setLimitsDeg( 420.0f, 10.0f );
  motor2.setModePosition();
  //motor1.setModeVelocity();
  //motor1.setAngleDeg( 0 );
  motor2.setStateClosedLoop();

  //motor2.init();
  motor3.reset();
  motor3.setLimitsDeg( 420.0f, 10.0f );
  motor3.setModePosition();
  //motor2.setAngleDeg( 0 );
  motor3.setStateClosedLoop();

  motor1.setAngleDeg( 0 );
  motor2.setAngleDeg( 0 );
  motor3.setAngleDeg( 0 );
  can_motors.delayWithCANlogs( 2000 );

  motor1.setAngleDeg( 20 );
  can_motors.delayWithCANlogs( 1000 );

  motor1.setAngleDeg( -20 );
  can_motors.delayWithCANlogs( 1000 );

  motor1.setAngleDeg( 40 );
  can_motors.delayWithCANlogs( 1000 );

  motor1.setAngleDeg( -40 );
  can_motors.delayWithCANlogs( 1000 );

  motor1.setAngleDeg( 0 );
  can_motors.delayWithCANlogs( 1000 );

#if 1
  // ---------------------------------------------- motor2 test
  motor2.setAngleDeg( 20 );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -20 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor2.setAngleDeg( 40 );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -40 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor2.setAngleDeg( 60 );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -50 );
  can_motors.delayWithCANlogs( 1000 );

  //
  //motor2.setAngleDeg( 80, 0.5f, 0.0f );
  //can_motors.delayWithCANlogs( 1000 );

  //motor1.setAngleDeg( -80, 0.5f, 0.0f );
  //can_motors.delayWithCANlogs( 1000 );

  //
  //motor2.setAngleDeg( 90, 0.5f, 0.0f );
  //can_motors.delayWithCANlogs( 1000 );

  //motor1.setAngleDeg( -100, 0.5f, 0.0f );
  //can_motors.delayWithCANlogs( 1000 );

  //
  motor2.setAngleDeg( 0, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 2000 );


  // ---------------------------------------------- motor3 test
  motor3.setAngleDeg( 20, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor3.setAngleDeg( -20, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor3.setAngleDeg( 40, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor3.setAngleDeg( -40, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor3.setAngleDeg( 60, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor3.setAngleDeg( -60, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor3.setAngleDeg( 80, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor3.setAngleDeg( -80, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor3.setAngleDeg( 100, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor3.setAngleDeg( -90, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );
/*
  //
  motor2.setAngleDeg( 120, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -120, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );
*/
  //
  motor3.setAngleDeg( 0, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );
#endif

/*
  while ( true )
  {
    can_motors.delayWithCANlogs( 500 );
    motor1.requestEncoderEstimates();
    //motor3.requestBusVoltageCurrent();
    motor1.readAllData();
  }
*/
  // --------------------------------------- motor3
  //motor3.init();
  //can_motors.delayWithCANlogs( 4000 );
  motor1.reset();

  //can_motors.delayWithCANlogs( 4000 );

  //motor3.calibrateMotor();
  //motor3.calibrateEncoder();
  //can_motors.delayWithCANlogs( 2000 );


  motor1.setModePosition();
  motor1.setStateClosedLoop();

  int iter = 0;
  while ( true )
  {
    can_motors.checkCanHealth();

    ++iter;
    float max_speed = 40.0f + (iter % 8) * 30.0f;
    logg( "max_speed %0.2f deg per sec", max_speed );
    motor1.setLimitsDeg( max_speed, 15.0f );
    motor2.setLimitsDeg( max_speed, 10.0f );
    motor3.setLimitsDeg( max_speed, 10.0f );

    motor1.setAngleDeg( 0.0f );
    can_motors.delayWithCANlogs( 2500 );

    for ( int k = -3; k < 5; ++k )
    {
      float pos = k * 20.0f;

      motor1.setAngleDeg( pos );
      motor1.waitForTargetAngle();
    }

    motor1.setAngleDeg( 0.0f );
    can_motors.delayWithCANlogs( 2000 );

    for ( int k = -4; k < 4; ++k )
    {
      float pos = k * 20.0f;

      motor2.setAngleDeg( pos );
      motor2.waitForTargetAngle();
    }

    motor2.setAngleDeg( 0.0f );
    can_motors.delayWithCANlogs( 2000 );

    for ( int k = -4; k <= 4; ++k )
    {
      float pos = k * 20.0f;

      motor3.setAngleDeg( pos );
      motor3.waitForTargetAngle();
    }

    motor3.setAngleDeg( 0.0f );
    can_motors.delayWithCANlogs( 2000 );
  }

  motor2.setStateIdle();
  motor3.setStateIdle();
  motor1.setStateIdle();
}

