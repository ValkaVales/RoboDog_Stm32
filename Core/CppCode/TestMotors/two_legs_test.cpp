#include "two_legs_test.h"
#include <Dbg/dbg.h>
#include <zygo/math/common/scalar.h>


#ifdef TWO_LEGS_TEST

void logBusErrors( MyCan& can );


TwoLegsTest::TwoLegsTest(
    MyCan& can_motors
    , int motor0_node_id
    , int motor2_node_id
    , int motor3_node_id

    , int motor1_node_id
    , int motor4_node_id
    , int motor5_node_id

    , RobotDogConfig const& config
  )
  : can_motors ( can_motors )

#ifdef TEST_FORWARD_MOTORS
  // forward motors
//  , motor0( can_motors, motor0_node_id, config.actuators.abduction .max_velocity_deg_s, config.actuators.abduction.max_torque_nm, 9.0f,   3.0f )        // abduction left
//  , motor1( can_motors, motor1_node_id, config.actuators.abduction .max_velocity_deg_s, config.actuators.abduction.max_torque_nm, 9.0f, -22.0f )        // abduction right
  , motor0( can_motors, motor0_node_id, config.actuators.abduction .max_velocity_deg_s, config.actuators.abduction.max_torque_nm, 9.0f,  12.0f )        // abduction left
  , motor1( can_motors, motor1_node_id, config.actuators.abduction .max_velocity_deg_s, config.actuators.abduction.max_torque_nm, 9.0f, -12.0f )        // abduction right

  // left
  , motor2( can_motors, motor2_node_id, config.actuators.hip       .max_velocity_deg_s, config.actuators.hip      .max_torque_nm, 8.0f,  35.0f, true )  // hip
  , motor3( can_motors, motor3_node_id, config.actuators.hip       .max_velocity_deg_s, config.actuators.hip      .max_torque_nm, 8.0f,  10.0f )        // knee

  // right
  , motor4( can_motors, motor4_node_id, config.actuators.knee      .max_velocity_deg_s, config.actuators.knee     .max_torque_nm, 8.0f, -11.0f, true )  // hip
  , motor5( can_motors, motor5_node_id, config.actuators.knee      .max_velocity_deg_s, config.actuators.knee     .max_torque_nm, 8.0f,   1.0f )        // knee
#else
  // rear motors
//  , motor0( can_motors, motor0_node_id, config.actuators.abduction .max_velocity_deg_s, config.actuators.abduction.max_torque_nm, 9.0f,   5.0f, true )        // abduction RIGHT
//  , motor1( can_motors, motor1_node_id, config.actuators.abduction .max_velocity_deg_s, config.actuators.abduction.max_torque_nm, 9.0f,   3.0f, true )        // abduction LEFT
  , motor0( can_motors, motor0_node_id, config.actuators.abduction .max_velocity_deg_s, config.actuators.abduction.max_torque_nm, 9.0f,  14.0f, true )        // abduction RIGHT
  , motor1( can_motors, motor1_node_id, config.actuators.abduction .max_velocity_deg_s, config.actuators.abduction.max_torque_nm, 9.0f,  18.0f, true )        // abduction LEFT

  // left
  , motor2( can_motors, motor2_node_id, config.actuators.hip       .max_velocity_deg_s, config.actuators.hip      .max_torque_nm, 8.0f, -22.0f )        // hip
  , motor3( can_motors, motor3_node_id, config.actuators.hip       .max_velocity_deg_s, config.actuators.hip      .max_torque_nm, 8.0f, -26.0f, true )  // knee

  // right
  , motor4( can_motors, motor4_node_id, config.actuators.knee      .max_velocity_deg_s, config.actuators.knee     .max_torque_nm, 8.0f,  13.0f )        // hip
  , motor5( can_motors, motor5_node_id, config.actuators.knee      .max_velocity_deg_s, config.actuators.knee     .max_torque_nm, 8.0f,  -2.0f, true )  // knee
#endif
{
}

void TwoLegsTest::setHipKneeMotorsAnglesDeg1( Real q1, Real q2 )
{
  logg( "TwoLegsTest::setHipKneeMotorsAnglesDeg1( %0.1f, %0.1f )", q1, q2 );
  motor2.setAngleDeg( q1 );
  motor3.setAngleDeg( q2 + q1 );
}

void TwoLegsTest::setHipKneeMotorsAnglesDeg2( Real q1, Real q2 )
{
  logg( "TwoLegsTest::setHipKneeMotorsAnglesDeg2( %0.1f, %0.1f )", q1, q2 );
  motor4.setAngleDeg( q1 );
  motor5.setAngleDeg( q2 + q1 );
}

void TwoLegsTest::runTests0_zeroPosition( bool use_abduction )
{
  logg( "TwoLegsTest::runTests0_zeroPosition()" );

  if ( use_abduction )
  {
    motor0.reset();
    motor1.reset();

    motor0.setLimitsDegSimple( 30.0f, 15.0f );
    motor1.setLimitsDegSimple( 30.0f, 15.0f );

    motor0.requestEncoderIndexSearch();
    motor1.requestEncoderIndexSearch();

    motor0.waitForIdle();
    motor1.waitForIdle();

    motor0.setModePosition( true );
    motor1.setModePosition( true );

    motor0.setStateClosedLoop();
    motor1.setStateClosedLoop();
  }

  motor2.reset();
  motor2.setLimitsDegSimple( 20.0f, 2.0f );
  motor2.setModePosition();
  motor2.setStateClosedLoop();

  motor3.reset();
  motor3.setLimitsDegSimple( 20.0f, 2.0f );
  motor3.setModePosition();
  motor3.setStateClosedLoop();

  motor4.reset();
  motor4.setLimitsDegSimple( 20.0f, 2.0f );
  motor4.setModePosition();
  motor4.setStateClosedLoop();

  motor5.reset();
  motor5.setLimitsDegSimple( 20.0f, 2.0f );
  motor5.setModePosition();
  motor5.setStateClosedLoop();

  if ( use_abduction )
  {
    motor0.setAngleDeg( 0 );
    motor1.setAngleDeg( 0 );
  }

  motor2.setAngleDeg( 0 );
  motor3.setAngleDeg( 0 );
  motor4.setAngleDeg( 0 );
  motor5.setAngleDeg( 0 );

  if ( use_abduction )
  {
    motor0.waitForTargetAngle();
    motor1.waitForTargetAngle();
  }

  motor2.waitForTargetAngle();
  motor3.waitForTargetAngle();
  motor4.waitForTargetAngle();
  motor5.waitForTargetAngle();

  can_motors.delayWithCANlogs( 2000 );
/*
  if ( use_abduction )
  {
    motor0.setStateIdle();
    motor1.setStateIdle();
  }

  motor2.setStateIdle();
  motor3.setStateIdle();
  motor4.setStateIdle();
  motor5.setStateIdle();
*/
  while ( true ) {}
}

void TwoLegsTest::runTests( bool use_abduction )
{
  logg( "TwoLegsTest::runTests()" );

  motor2.reset();
  motor2.setLimitsDegSimple( 420.0f, 10.0f );
  motor2.setStateIdle();

  motor3.reset();
  motor3.setLimitsDegSimple( 420.0f, 10.0f );
  motor3.setStateIdle();

  motor4.reset();
  motor4.setLimitsDegSimple( 420.0f, 10.0f );
  motor4.setStateIdle();

  motor5.reset();
  motor5.setLimitsDegSimple( 420.0f, 10.0f );
  motor5.setStateIdle();

  if ( use_abduction )
  {
    motor0.reset();
    motor1.reset();
    motor0.setLimitsDegSimple( 120.0f, 15.0f );
    motor1.setLimitsDegSimple( 120.0f, 15.0f );

    motor0.requestEncoderIndexSearch();
    motor1.requestEncoderIndexSearch();

    motor0.waitForIdle();
    motor1.waitForIdle();

    motor0.setModePosition( true );
    motor1.setModePosition( true );

    motor0.setStateClosedLoop();
    motor1.setStateClosedLoop();
/*
    motor0.setModeVelocity();
    motor1.setModeVelocity();

    motor0.setVelocityDeg( 10.0f );
    motor1.setVelocityDeg( 10.0f );

    can_motors.delayWithCANlogs( 2000 );

    motor0.setVelocityDeg( 0.0f );
    motor1.setVelocityDeg( 0.0f );

    motor0.setModePosition();
    motor1.setModePosition();
*/
    motor0.setAngleDeg( 0.0f );
    motor1.setAngleDeg( 0.0f );
  }

  //while ( true ) {}

  //motor2.reset();
  //motor2.setLimitsDegSimple( 420.0f, 10.0f );
  motor2.setModePosition();
  motor2.setStateClosedLoop();

  //motor3.reset();
  //motor3.setLimitsDegSimple( 420.0f, 10.0f );
  motor3.setModePosition();
  motor3.setStateClosedLoop();

  //motor4.reset();
  //motor4.setLimitsDegSimple( 420.0f, 10.0f );
  motor4.setModePosition();
  motor4.setStateClosedLoop();

  //motor5.reset();
  //motor5.setLimitsDegSimple( 420.0f, 10.0f );
  motor5.setModePosition();
  motor5.setStateClosedLoop();

  motor2.setAngleDeg( 0 );
  motor3.setAngleDeg( 0 );
  motor4.setAngleDeg( 0 );
  motor5.setAngleDeg( 0 );

  if ( use_abduction )
  {
    motor0.setLimitsDegSimple( 220.0f, 15.0f );
    motor1.setLimitsDegSimple( 220.0f, 15.0f );

    motor0.setAngleDeg( 0 );
    motor1.setAngleDeg( 0 );
    can_motors.delayWithCANlogs( 2000 );

    motor0.setAngleDeg( 15 );
    motor1.setAngleDeg( 15 );
    motor0.waitForTargetAngle();
    motor1.waitForTargetAngle();

    motor0.setAngleDeg( -15 );
    motor1.setAngleDeg( -15 );
    motor0.waitForTargetAngle();
    motor1.waitForTargetAngle();

    motor0.setAngleDeg( 30 );
    motor1.setAngleDeg( 30 );
    motor0.waitForTargetAngle();
    motor1.waitForTargetAngle();

    motor0.setAngleDeg( -30 );
    motor1.setAngleDeg( -30 );
    motor0.waitForTargetAngle();
    motor1.waitForTargetAngle();

    motor0.setAngleDeg( 0 );
    motor1.setAngleDeg( 0 );
    motor0.waitForTargetAngle();
    motor1.waitForTargetAngle();
  }

  //while ( true ) {}

#if 1
  // ---------------------------------------------- hip test
  motor2.setAngleDeg( 20 );
  motor4.setAngleDeg( 20 );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -20 );
  motor4.setAngleDeg( -20 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor2.setAngleDeg( 40 );
  motor4.setAngleDeg( 40 );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -40 );
  motor4.setAngleDeg( -40 );
  can_motors.delayWithCANlogs( 1000 );

#ifdef TEST_FORWARD_MOTORS
  motor2.setAngleDeg( 60 );
  motor4.setAngleDeg( 60 );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -50 );
  motor4.setAngleDeg( -50 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor2.setAngleDeg( 90 );
  motor4.setAngleDeg( 90 );
  can_motors.delayWithCANlogs( 1000 );
#else
  motor2.setAngleDeg( 50 );
  motor4.setAngleDeg( 50 );
  can_motors.delayWithCANlogs( 1000 );

  motor2.setAngleDeg( -90 );
  motor4.setAngleDeg( -90 );
  can_motors.delayWithCANlogs( 1000 );
#endif

  //
  motor2.setAngleDeg( 0 );
  motor4.setAngleDeg( 0 );
  can_motors.delayWithCANlogs( 2000 );


  // ---------------------------------------------- knee test
  motor3.setAngleDeg( 20 );
  motor5.setAngleDeg( 20 );
  can_motors.delayWithCANlogs( 1000 );

  motor3.setAngleDeg( -20 );
  motor5.setAngleDeg( -20 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor3.setAngleDeg( 40 );
  motor5.setAngleDeg( 40 );
  can_motors.delayWithCANlogs( 1000 );

  motor3.setAngleDeg( -40 );
  motor5.setAngleDeg( -40 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor3.setAngleDeg( 60 );
  motor5.setAngleDeg( 60 );
  can_motors.delayWithCANlogs( 1000 );

  motor3.setAngleDeg( -60 );
  motor5.setAngleDeg( -60 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor3.setAngleDeg( 80 );
  motor5.setAngleDeg( 80 );
  can_motors.delayWithCANlogs( 1000 );

  motor3.setAngleDeg( -80 );
  motor5.setAngleDeg( -80 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor3.setAngleDeg( 100 );
  motor5.setAngleDeg( 100 );
  can_motors.delayWithCANlogs( 1000 );

  motor3.setAngleDeg( -100 );
  motor5.setAngleDeg( -100 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor3.setAngleDeg( 120 );
  motor5.setAngleDeg( 120 );
  can_motors.delayWithCANlogs( 1000 );

  motor3.setAngleDeg( -120 );
  motor5.setAngleDeg( -120 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor3.setAngleDeg( 130 );
  motor5.setAngleDeg( 130 );
  can_motors.delayWithCANlogs( 1000 );

  motor3.setAngleDeg( -130 );
  motor5.setAngleDeg( -130 );
  can_motors.delayWithCANlogs( 1000 );

  //
  motor3.setAngleDeg( 0 );
  motor5.setAngleDeg( 0 );
  can_motors.delayWithCANlogs( 1000 );
#endif

  // --------------------------------------- abduction
  if ( use_abduction )
  {
    motor0.reset();
    motor1.reset();

    motor0.setModePosition();
    motor0.setStateClosedLoop();

    motor1.setModePosition();
    motor1.setStateClosedLoop();
  }

  int iter = 0;
  while ( true )
  {
    can_motors.checkCanHealth();
    logBusErrors( can_motors );

    ++iter;
    Real max_speed = 40.0f + (iter % 8) * 30.0f;
    logg( "max_speed %0.2f deg per sec", max_speed );

    if ( use_abduction )
    {
      motor0.setLimitsDegSimple( max_speed, 15.0f );
      motor1.setLimitsDegSimple( max_speed, 15.0f );
    }

    motor2.setLimitsDegSimple( max_speed, 10.0f );
    motor3.setLimitsDegSimple( max_speed, 10.0f );
    motor4.setLimitsDegSimple( max_speed, 10.0f );
    motor5.setLimitsDegSimple( max_speed, 10.0f );

    if ( use_abduction )
    {
      motor0.setAngleDeg( 0.0f );
      motor1.setAngleDeg( 0.0f );
      can_motors.delayWithCANlogs( 2500 );

      for ( int k = -4; k < 5; ++k )
      {
        Real pos = k * 15.0f;

        motor0.setAngleDeg( pos );
        motor1.setAngleDeg( pos );
        motor0.waitForTargetAngle();
        motor1.waitForTargetAngle();
      }

      motor0.setAngleDeg( 0.0f );
      motor1.setAngleDeg( 0.0f );
      can_motors.delayWithCANlogs( 2000 );
    }

    for ( int k = -3; k < 4; ++k )
    {
      Real pos = k * 16.0f;

      motor2.setAngleDeg( pos );
      motor4.setAngleDeg( pos );
      motor2.waitForTargetAngle();
      motor4.waitForTargetAngle();
    }

    motor2.setAngleDeg( 0.0f );
    motor4.setAngleDeg( 0.0f );
    can_motors.delayWithCANlogs( 2000 );

    for ( int k = -4; k <= 4; ++k )
    {
      Real pos = k * 20.0f;

      motor3.setAngleDeg( pos );
      motor5.setAngleDeg( pos );
      motor3.waitForTargetAngle();
      motor5.waitForTargetAngle();
    }

    motor3.setAngleDeg( 0.0f );
    motor5.setAngleDeg( 0.0f );
    can_motors.delayWithCANlogs( 2000 );
  }

  if ( use_abduction )
  {
    motor0.setStateIdle();
    motor1.setStateIdle();
  }

  motor2.setStateIdle();
  motor3.setStateIdle();
  motor4.setStateIdle();
  motor5.setStateIdle();
}


void TwoLegsTest::waitForHipsKnees()
{
  motor2.waitForTargetAngle();
  motor3.waitForTargetAngle();
  motor4.waitForTargetAngle();
  motor5.waitForTargetAngle();
}

void TwoLegsTest::runTests2( bool use_abduction )
{
  logg( "TwoLegsTest::runTests2()" );

  if ( use_abduction )
  {
    motor0.reset();
    motor1.reset();

    motor0.setLimitsDegSimple( 320.0f, 10.0f );
    motor1.setLimitsDegSimple( 320.0f, 10.0f );

    motor0.requestEncoderIndexSearch();
    motor1.requestEncoderIndexSearch();

    motor0.waitForIdle();
    motor1.waitForIdle();

    motor0.setModePosition( true );
    motor1.setModePosition( true );

    motor0.setStateClosedLoop();
    motor1.setStateClosedLoop();
  }

  motor2.reset();
  motor2.setLimitsDegSimple( 420.0f, 10.0f );
  motor2.setModePosition( true );
  motor2.setStateClosedLoop();

  motor3.reset();
  motor3.setLimitsDegSimple( 420.0f, 10.0f );
  motor3.setModePosition( true );
  motor3.setStateClosedLoop();

  motor4.reset();
  motor4.setLimitsDegSimple( 420.0f, 10.0f );
  motor4.setModePosition( true );
  motor4.setStateClosedLoop();

  motor5.reset();
  motor5.setLimitsDegSimple( 420.0f, 10.0f );
  motor5.setModePosition( true );
  motor5.setStateClosedLoop();

  if ( use_abduction )
  {
    motor0.setAngleDeg( 0 );
    motor1.setAngleDeg( 0 );
  }

  motor2.setAngleDeg( 0 );
  motor3.setAngleDeg( 0 );
  motor4.setAngleDeg( 0 );
  motor5.setAngleDeg( 0 );
  HAL_Delay( 3000 );

  // -----------------------------------------
  for ( int i = 0; i < 2; ++i )
  {
    setHipKneeMotorsAnglesDeg1( 60, 0 );
    setHipKneeMotorsAnglesDeg2( 60, 0 );
    waitForHipsKnees();
    HAL_Delay( 1000 );

    setHipKneeMotorsAnglesDeg1( -60, 0 );
    setHipKneeMotorsAnglesDeg2( -60, 0 );
    waitForHipsKnees();
    HAL_Delay( 2000 );
  }

  // -----------------------------------------
  setHipKneeMotorsAnglesDeg1( 60, 0 );
  setHipKneeMotorsAnglesDeg2( 60, 0 );
  waitForHipsKnees();
  HAL_Delay( 2000 );

  for ( int i = 0; i < 2; ++i )
  {
    setHipKneeMotorsAnglesDeg1( 60, 135 );
    setHipKneeMotorsAnglesDeg2( 60, 135 );
    waitForHipsKnees();
    HAL_Delay( 1000 );

    setHipKneeMotorsAnglesDeg1( 60, -135 );
    setHipKneeMotorsAnglesDeg2( 60, -135 );
    waitForHipsKnees();
    HAL_Delay( 1500 );
  }

  // -----------------------------------------
  setHipKneeMotorsAnglesDeg1( -60, 0 );
  setHipKneeMotorsAnglesDeg2( -60, 0 );
  waitForHipsKnees();
  HAL_Delay( 2000 );

  for ( int i = 0; i < 2; ++i )
  {
    setHipKneeMotorsAnglesDeg1( -60, 135 );
    setHipKneeMotorsAnglesDeg2( -60, 135 );
    waitForHipsKnees();
    HAL_Delay( 1000 );

    setHipKneeMotorsAnglesDeg1( -60, -50 );
    setHipKneeMotorsAnglesDeg2( -60, -50 );
    waitForHipsKnees();
    HAL_Delay( 1500 );
  }

  setHipKneeMotorsAnglesDeg1( 0, 0 );
  setHipKneeMotorsAnglesDeg2( 0, 0 );
  waitForHipsKnees();

  if ( use_abduction )
  {
    motor0.setStateIdle();
    motor1.setStateIdle();
  }

  motor2.setStateIdle();
  motor3.setStateIdle();
  motor4.setStateIdle();
  motor5.setStateIdle();

  while ( true ) {}
}

#endif // TWO_LEGS_TEST
