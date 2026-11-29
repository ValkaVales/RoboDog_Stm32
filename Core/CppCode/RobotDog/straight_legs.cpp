#include "straight_legs.h"
#include "dog_platform.h"


// The fastest joint moves at most this fast (the knee: about 43 deg between the stand and the straight leg - 2 s).
static const Real RAMP_PEAK_JOINT_SPEED_DEG_S = 40.0f;


StraightLegsController::StraightLegsController(
    RobotDog_Leg& leg_fl
  , RobotDog_Leg& leg_fr
  , RobotDog_Leg& leg_rl
  , RobotDog_Leg& leg_rr
)
  : legs { &leg_fl, &leg_fr, &leg_rl, &leg_rr }
{
}

bool StraightLegsController::start( Vector3 const& stand_pos, double time )
{
  state = State::IDLE;

  if ( activeLegsCount( legs ) == 0 )
  {
    DOG_LOG_ERR( "StraightLegs: there are no active legs" );
    return false;
  }

  const phys::JointAngles zero_q = phys::JointAngles::fromDeg( 0.0, 0.0, 0.0 );

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    // Where the way back ends. Pure math, seeded with what the leg is commanded to now - which is this very pose.
    phys::JointAngles seed = zero_q;
    leg->motors().lastCommandedJointAnglesRad( seed );

    if ( !leg->kinematics().inverse( stand_pos, seed, stand_q[i] ) )
    {
      DOG_LOG_ERR( "StraightLegs: %s has no stand pose - target (%0.1f, %0.1f, %0.1f) mm", leg->name(), stand_pos.x * 1000.0f, stand_pos.y * 1000.0f, stand_pos.z * 1000.0f );
      return false;
    }

    if ( !leg->kinematics().isInsideLimits( zero_q ) )
    {
      DOG_LOG_ERR( "StraightLegs: %s zero pose outside its limits - all joints at zero is outside the joint limits", leg->name() );
      return false;
    }
  }

  if ( !beginRamp( false, time ) )
    return false;

  DOG_LOG( "StraightLegs: every joint to zero in %0.1f s; the body rises as the legs straighten", ramp.duration() );
  return true;
}

bool StraightLegsController::returnToStand( double time )
{
  if ( state == State::IDLE )
    return false;

  if ( state == State::AT_STAND || state == State::MOVING_TO_STAND )
    return true;

  return beginRamp( true, time );
}

bool StraightLegsController::straighten( double time )
{
  if ( state == State::IDLE )
    return false;

  if ( state == State::STRAIGHT || state == State::MOVING_TO_STRAIGHT )
    return true;

  return beginRamp( false, time );
}

bool StraightLegsController::beginRamp( bool to_stand, double time )
{
  phys::JointAngles targets[LEGS_COUNT];
  for ( int i = 0; i < LEGS_COUNT; ++i )
    targets[i] = to_stand ? stand_q[i] : phys::JointAngles::fromDeg( 0.0, 0.0, 0.0 );

  if ( !ramp.begin( legs, targets, RAMP_PEAK_JOINT_SPEED_DEG_S, time ) )
    return false;

  state = to_stand ? State::MOVING_TO_STAND : State::MOVING_TO_STRAIGHT;
  return true;
}

bool StraightLegsController::update( double time )
{
  if ( state != State::MOVING_TO_STRAIGHT && state != State::MOVING_TO_STAND )
    return true; // holding: the last target stays in the drives (and is refreshed by the keepalive)

  if ( !ramp.update( legs, time ) )
    return false;

  if ( !ramp.isRunning() )
  {
    const bool at_stand = state == State::MOVING_TO_STAND;
    state = at_stand ? State::AT_STAND : State::STRAIGHT;

    DOG_LOG( at_stand ? "StraightLegs: back at the stand pose" : "StraightLegs: the legs are straight - every joint at zero" );
  }

  return true;
}
