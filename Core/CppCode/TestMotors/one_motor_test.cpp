#include "one_motor_test.h"
#include <Dbg/dbg.h>
#include <zygo/math/common/scalar.h>


#ifdef ONE_MOTOR_TEST

OneMotorTest::OneMotorTest(
      MyCan& can_motors
    , int motor_node_id
    , RobotDogConfig const& config
  )
  : can_motors ( can_motors )
  , motor( can_motors, motor_node_id, config.actuators.hip.max_velocity_deg_s, config.actuators.hip.max_torque_nm, 8.0f, 0.0f )
{
}

void OneMotorTest::runTests0_zeroPosition()
{
  logg( "OneMotorTest::runTests0_zeroPosition()" );

  motor.reset();
  motor.setLimitsDegSimple( 300.0f, 10.0f );
  motor.setModePosition();
  motor.setStateClosedLoop();

  motor.setAngleDeg( 119 );
  motor.waitForTargetAngle();

  can_motors.delayWithCANlogs( 2000 );

  motor.setStateIdle();

  while ( true ) {}
}

#endif // ONE_MOTOR_TEST
