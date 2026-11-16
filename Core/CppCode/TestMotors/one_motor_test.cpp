#include "one_motor_test.h"
#include <Dbg/dbg.h>


// Gentle on purpose: nobody knows what is bolted to the shaft.
static const float TEST_VELOCITY_DEG_S = 60.0f; // at the output
static const float TEST_CURRENT_A      = 3.0f;
static const u32   HOLD_MS             = 2000;


OneMotorTest::OneMotorTest( MyCan& can, int node_id, RobotDogConfig const& config )
  // The hip actuator's numbers: a GIM6010-8. No zero addon, not inverted - the drive's own zero and direction.
  : node_id ( node_id )
  , motor( can, static_cast<u8>( node_id ), config.actuators.hip.max_velocity_deg_s, config.actuators.hip.max_torque_nm, config.actuators.hip.gear_ratio, 0.0f )
{
}

bool OneMotorTest::run( float angle_deg )
{
  logg( "OneMotorTest: node %d to %0.1f deg", node_id, angle_deg );

  bool ok = motor.reset()
         && motor.setLimitsDegSimple( TEST_VELOCITY_DEG_S, TEST_CURRENT_A )
         && motor.setModePosition()
         && motor.setStateClosedLoop();

  if ( !ok )
    logErr( "OneMotorTest: node %d did not start", node_id );

  if ( ok )
  {
    ok = motor.setAngleDeg( angle_deg ) && motor.waitForTargetAngle();

    if ( ok )
      logg( "OneMotorTest: at %0.2f deg, holding for %lu ms", motor.curPosDeg( true ), (unsigned long)HOLD_MS );
    else
      logErr( "OneMotorTest: node %d did not reach %0.1f deg (it is at %0.2f)", node_id, angle_deg, motor.curPosDeg( true ) );

    HAL_Delay( HOLD_MS );
  }

  // Released whatever happened above.
  if ( !motor.setStateIdle() )
  {
    logErr( "OneMotorTest: node %d does not confirm IDLE", node_id );
    ok = false;
  }

  return ok;
}
