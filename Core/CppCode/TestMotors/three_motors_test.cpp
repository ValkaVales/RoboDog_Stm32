#include "three_motors_test.h"
#include <Dbg/dbg.h>
#include <zygo/math/common/scalar.h>


#ifdef THREE_MOTORS_TEST

ThreeMotorsTest::ThreeMotorsTest(
      MyCan& can_motors
    , int motor1_node_id
    , int motor2_node_id
    , int motor3_node_id
    , RobotDogConfig const& config
  )
  : can_motors ( can_motors )

  , motor0( can_motors, motor1_node_id, config.actuators.abduction .max_velocity_deg_s, config.actuators.abduction.max_torque_nm, 9.0f,   4.0f )        // abduction
  , motor1( can_motors, motor2_node_id, config.actuators.hip       .max_velocity_deg_s, config.actuators.hip      .max_torque_nm, 8.0f, -34.0f, true )        // hip
  , motor2( can_motors, motor3_node_id, config.actuators.knee      .max_velocity_deg_s, config.actuators.knee     .max_torque_nm, 8.0f,  14.0f )  // knee
{
}

void ThreeMotorsTest::setTwoMotorsAnglesDeg( Real q1, Real q2 )
{
  logg( "ThreeMotorsTest::setTwoMotorsAnglesDeg( %0.1f, %0.1f )", q1, q2 );
  motor1.setAngleDeg( q1 );
  motor2.setAngleDeg( q2 + q1 );
}

void ThreeMotorsTest::runTests0_zeroPosition( bool use_motor0 )
{
  logg( "ThreeMotorsTest::runTests0_zeroPosition()" );

  if ( use_motor0 )
  {
    motor0.reset();
    motor0.setLimitsDegSimple( 30.0f, 15.0f );
    motor0.calibrateEncoderIndex();
    motor0.setModePosition();
    motor0.setStateClosedLoop();
  }

  motor1.reset();
  motor1.setLimitsDegSimple( 20.0f, 2.0f );
  motor1.setModePosition();
  motor1.setStateClosedLoop();

  motor2.reset();
  motor2.setLimitsDegSimple( 20.0f, 2.0f );
  motor2.setModePosition();
  motor2.setStateClosedLoop();

  if ( use_motor0 )
  {
    //motor0.setAngleDeg( 30 );
    //HAL_Delay( 2000 );
    //motor0.setAngleDeg( -30 );
    //HAL_Delay( 2000 );
    motor0.setAngleDeg( 0 );
    //HAL_Delay( 2000 );
  }

  //motor1.setAngleDeg(  30 );
  //HAL_Delay( 3000 );
  //motor1.setAngleDeg( -30 );
  //HAL_Delay( 3000 );
  //motor1.setAngleDeg(  60 );
  //HAL_Delay( 3000 );
  //motor1.setAngleDeg( -60 );
  //HAL_Delay( 3000 );
  motor1.setAngleDeg( 0 );
  //HAL_Delay( 3000 );

  //motor2.setAngleDeg( 30 );
  //HAL_Delay( 2000 );
  //motor2.setAngleDeg( -30 );
  //HAL_Delay( 2000 );
  motor2.setAngleDeg( 0 );
  //HAL_Delay( 2000 );



  //motor1.setAngleDeg( 0 );
  //motor2.setAngleDeg( 0 );

  if ( use_motor0 )
    motor0.waitForTargetAngle();

  motor1.waitForTargetAngle();
  motor2.waitForTargetAngle();

  can_motors.delayWithCANlogs( 2000 );

  if ( use_motor0 )
    motor0.setStateIdle();

  motor1.setStateIdle();
  motor2.setStateIdle();

  while ( true ) {}
}

void ThreeMotorsTest::runTests( bool use_motor0 )
{
  logg( "ThreeMotorsTest::runTests()" );

  if ( use_motor0 )
  {
    motor0.reset();
    motor0.setLimitsDegSimple( 320.0f, 10.0f );
    motor0.calibrateEncoderIndex();
    motor0.setModePosition();
    motor0.setStateClosedLoop();

    //can_motors.delayWithCANlogs( 5000 );

    motor0.setModeVelocity();
    motor0.setVelocityDeg( 10.0f );

    can_motors.delayWithCANlogs( 2000 );
    motor0.setVelocityDeg( 0.0f );
    motor0.setModePosition();
  }

  //HomingConfig homing_config;
  //homing_config.stop_angle_deg = -100.0f;
  //homing_config.homing_dir     = -1.0f;
  //motor1.homeToHardStop( homing_config );
  //can_motors.delayWithCANlogs( 1000 );
  //motor1.setAngleDeg( 0 );

  //motor1.init();
  motor1.reset();
  motor1.setLimitsDegSimple( 420.0f, 10.0f );
  motor1.setModePosition();
  motor1.setStateClosedLoop();

  motor2.reset();
  motor2.setLimitsDegSimple( 420.0f, 10.0f );
  motor2.setModePosition();
  motor2.setStateClosedLoop();

  if ( use_motor0 )
  {
    motor0.setAngleDeg( 0 );
    motor1.setAngleDeg( 0 );
    motor2.setAngleDeg( 0 );
    can_motors.delayWithCANlogs( 2000 );

    motor0.setAngleDeg( 20 );
    can_motors.delayWithCANlogs( 1000 );

    motor0.setAngleDeg( -20 );
    can_motors.delayWithCANlogs( 1000 );

    motor0.setAngleDeg( 40 );
    can_motors.delayWithCANlogs( 1000 );

    motor0.setAngleDeg( -40 );
    can_motors.delayWithCANlogs( 1000 );

    motor0.setAngleDeg( 0 );
    can_motors.delayWithCANlogs( 1000 );
  }

#if 1
  // ---------------------------------------------- motor1 test
  motor1.setAngleDeg( 20 );
  can_motors.delayWithCANlogs( 1000 );

  motor1.setAngleDeg( -20 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor1.setAngleDeg( 40 );
  can_motors.delayWithCANlogs( 1000 );

  motor1.setAngleDeg( -40 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor1.setAngleDeg( 60 );
  can_motors.delayWithCANlogs( 1000 );

  motor1.setAngleDeg( -50 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor1.setAngleDeg( 80, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor1.setAngleDeg( 90, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor1.setAngleDeg( 0, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 2000 );


  // ---------------------------------------------- motor2 test
  motor2.setAngleDeg( 20, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -20, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor2.setAngleDeg( 40, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -40, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor2.setAngleDeg( 60, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -60, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor2.setAngleDeg( 80, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -80, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor2.setAngleDeg( 100, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -100, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor2.setAngleDeg( 120, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -120, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor2.setAngleDeg( 130, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -130, 0.5f, 0.0f );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor2.setAngleDeg( 0, 0.5f, 0.0f );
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
  // --------------------------------------- motor0
  if ( use_motor0 )
  {
    motor0.reset();

    motor0.setModePosition();
    motor0.setStateClosedLoop();
  }

  int iter = 0;
  while ( true )
  {
    can_motors.checkCanHealth();

    ++iter;
    Real max_speed = 40.0f + (iter % 8) * 30.0f;
    logg( "max_speed %0.2f deg per sec", max_speed );

    if ( use_motor0 )
      motor0.setLimitsDegSimple( max_speed, 15.0f );

    motor1.setLimitsDegSimple( max_speed, 10.0f );
    motor2.setLimitsDegSimple( max_speed, 10.0f );

    if ( use_motor0 )
    {
      motor0.setAngleDeg( 0.0f );
      can_motors.delayWithCANlogs( 2500 );

      for ( int k = -3; k < 5; ++k )
      {
        Real pos = k * 20.0f;

        motor0.setAngleDeg( pos );
        motor0.waitForTargetAngle();
      }

      motor0.setAngleDeg( 0.0f );
      can_motors.delayWithCANlogs( 2000 );
    }

    for ( int k = -3; k < 4; ++k )
    {
      Real pos = k * 20.0f;

      motor1.setAngleDeg( pos );
      motor1.waitForTargetAngle();
    }

    motor1.setAngleDeg( 0.0f );
    can_motors.delayWithCANlogs( 2000 );

    for ( int k = -4; k <= 4; ++k )
    {
      Real pos = k * 20.0f;

      motor2.setAngleDeg( pos );
      motor2.waitForTargetAngle();
    }

    motor2.setAngleDeg( 0.0f );
    can_motors.delayWithCANlogs( 2000 );
  }

  if ( use_motor0 )
    motor0.setStateIdle();

  motor1.setStateIdle();
  motor2.setStateIdle();
}


void ThreeMotorsTest::runTests2( bool use_motor0 )
{
  logg( "ThreeMotorsTest::runTests2()" );

  if ( use_motor0 )
  {
    motor0.reset();
    motor0.setLimitsDegSimple( 320.0f, 10.0f );
    motor0.calibrateEncoderIndex();
    motor0.setModePosition( true );
    motor0.setStateClosedLoop();
  }

  motor1.reset();
  motor1.setLimitsDegSimple( 420.0f, 10.0f );
  motor1.setModePosition( true );
  motor1.setStateClosedLoop();

  motor2.reset();
  motor2.setLimitsDegSimple( 420.0f, 10.0f );
  motor2.setModePosition( true );
  motor2.setStateClosedLoop();

  if ( use_motor0 )
    motor0.setAngleDeg( 0 );

  motor1.setAngleDeg( 0 );
  motor2.setAngleDeg( 0 );
  HAL_Delay( 3000 );

  // -----------------------------------------
  for ( int i = 0; i < 2; ++i )
  {
    setTwoMotorsAnglesDeg( 60, 0 );
    motor1.waitForTargetAngle();
    motor2.waitForTargetAngle();
    HAL_Delay( 1000 );

    setTwoMotorsAnglesDeg( -60, 0 );
    motor1.waitForTargetAngle();
    motor2.waitForTargetAngle();
    HAL_Delay( 2000 );
  }

  // -----------------------------------------
  setTwoMotorsAnglesDeg( 60, 0 );
  motor1.waitForTargetAngle();
  HAL_Delay( 2000 );

  for ( int i = 0; i < 2; ++i )
  {
    setTwoMotorsAnglesDeg( 60, 135 );
    motor1.waitForTargetAngle();
    motor2.waitForTargetAngle();
    HAL_Delay( 1000 );

    setTwoMotorsAnglesDeg( 60, -135 );
    motor1.waitForTargetAngle();
    motor2.waitForTargetAngle();
    HAL_Delay( 1500 );
  }

  // -----------------------------------------
  setTwoMotorsAnglesDeg( -60, 0 );
  motor1.waitForTargetAngle();
  HAL_Delay( 2000 );

  for ( int i = 0; i < 2; ++i )
  {
    setTwoMotorsAnglesDeg( -60, 135 );
    motor1.waitForTargetAngle();
    motor2.waitForTargetAngle();
    HAL_Delay( 1000 );

    setTwoMotorsAnglesDeg( -60, -50 );
    motor1.waitForTargetAngle();
    motor2.waitForTargetAngle();
    HAL_Delay( 1500 );
  }

  setTwoMotorsAnglesDeg( 0, 0 );
  motor1.waitForTargetAngle();
  motor2.waitForTargetAngle();

  if ( use_motor0 )
    motor0.setStateIdle();

  motor1.setStateIdle();
  motor2.setStateIdle();

  while ( true ) {}
}

#endif // THREE_MOTORS_TEST
