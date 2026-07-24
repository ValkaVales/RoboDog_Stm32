#include "robot_dog_config.h"


JointConfig::JointConfig( Real min_angle_deg, Real max_angle_deg )
  : min_angle_deg ( min_angle_deg )
  , max_angle_deg ( max_angle_deg )
{
}


ActuatorConfig::ActuatorConfig( Real max_velocity_deg_s, Real max_torque_nm, Real gear_ratio, bool inverted )
  : max_velocity_deg_s ( max_velocity_deg_s )
  , max_torque_nm      ( max_torque_nm )
  , gear_ratio         ( gear_ratio )
  , inverted           ( inverted )
{
}


LegJointConfigs::LegJointConfigs()
  : abduction ( -108.0f, 105.0f )
  , hip       (  -60.0f,  90.0f )
  , knee      ( -135.0f, 135.0f )
{
}


LegActuatorConfigs::LegActuatorConfigs()
  : abduction (  50.0f, 10.0f, 9.0f, false )
  , hip       ( 120.0f,  6.0f, 8.0f, true  ) // 120 deg/s nominal, 420 max (with max voltage, without load)
  , knee      ( 120.0f,  6.0f, 8.0f, false )
{
}


RobotDogConfig::RobotDogConfig()
  : front_knee ( KneeBend::BACKWARD )
  , rear_knee  ( KneeBend::BACKWARD )

  , leg_origin_fl_mm (  250.0f, -170.0f, 400.0f )
  , leg_origin_fr_mm (  250.0f,  170.0f, 400.0f )
  , leg_origin_rl_mm ( -250.0f, -170.0f, 400.0f )
  , leg_origin_rr_mm ( -250.0f,  170.0f, 400.0f )
{
  // leg_kinematics defaults already describe the current leg:
  // hip_offset (0, 0, -60) mm, thigh 159 mm, shin 151 mm,
  // joint axis signs (+1, -1, -1), knee backward.
}
