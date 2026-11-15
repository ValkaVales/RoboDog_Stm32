#include "robot_dog_config.h"
#include <zygo/core/assert.h>
#include <zygo/math/common/scalar.h>


JointConfig::JointConfig( Real min_angle_deg, Real max_angle_deg )
  : min_angle_deg ( min_angle_deg )
  , max_angle_deg ( max_angle_deg )
{
}


ActuatorConfig::ActuatorConfig(
    Real max_velocity_deg_s
  , Real no_load_speed_deg_s
  , Real max_torque_nm
  , Real stall_torque_nm
  , Real cont_torque_nm
  , Real gear_ratio
)
  : max_velocity_deg_s  ( max_velocity_deg_s )
  , no_load_speed_deg_s ( no_load_speed_deg_s )
  , max_torque_nm       ( max_torque_nm )
  , stall_torque_nm     ( stall_torque_nm )
  , cont_torque_nm      ( cont_torque_nm )
  , gear_ratio          ( gear_ratio )
{
  // A command ceiling at or above the no-load speed means zero torque at the ceiling.
  ZgAssert( no_load_speed_deg_s > max_velocity_deg_s );

  // The current limit must sit under the voltage-limited line, otherwise there is no flat top.
  ZgAssert( stall_torque_nm >= max_torque_nm );
}

Real ActuatorConfig::cornerSpeedDegS() const
{
  if ( stall_torque_nm <= REAL_ZERO )
    return REAL_ZERO;

  return no_load_speed_deg_s * (REAL_ONE - max_torque_nm / stall_torque_nm);
}


LegJointConfigs::LegJointConfigs( JointConfig const& abduction, JointConfig const& hip, JointConfig const& knee )
  : abduction ( abduction )
  , hip       ( hip )
  , knee      ( knee )
{
}


// Design point for every actuator: a 32 V bus - the flat LiFePO4 discharge plateau, NOT the 35 V the pack shows right off the charger.
// The robot should behave the same at 80 % state of charge as at 100 %.
//
// ----------------------------------------------------------------- hip and knee: GIM6010-8
//
// From the datasheet plus the 6010-8 characteristic curve, which is a 24 V plot
// (its 285 rpm no-load / 12.3 rpm/V ~ 23 V):
//
//   no-load speed   285 rpm @ 24 V  ->  x 32/24  =  380 rpm  =  2280 deg/s
//   droop slope     (285 - 137) rpm / 9.7 N*m    =  15.3 rpm per N*m
//   extrapolated stall of that line              =  380 / 15.3  ~  25 N*m  @ 32 V
//   current-limited peak   25 A * 0.47 N*m/A     =  11 N*m  ->  9 N*m kept as margin
//   continuous             10.5 A * 0.47         =  5 N*m   (datasheet rated torque)
//
// The flat top runs to 2280 * (1 - 9/25) = ~1460 deg/s (243 rpm), so the 1500 deg/s command
// ceiling sits just past the corner with ~8.5 N*m still available.
//
// ----------------------------------------------- abduction: Eaglepower LA8308 KV90 + printed 9:1
//
// Planetary, sun 8 / planet 28 / ring 64 (8 + 2*28 = 64, consistent), sun driven, ring fixed, carrier out:  i = 1 + 64/8 = 9.
//
// The MOTOR is not what limits this joint. At 32 V it gives
//   no-load   90 rpm/V * 32 V = 2880 rpm  ->  320 rpm at the output  =  1920 deg/s
//   torque    22 A * (8.27/90) N*m/A = 2.0 N*m  ->  ~15 N*m at the output
// and its winding is so low-resistance (0.186 ohm) that the voltage-limited line only starts to bite near no-load - hence the very large stall_torque_nm below,
// which makes the modelled curve almost a rectangle. That is correct for this motor, unlike the GIM which really droops.
//
// The PRINTED GEARS are the limit, and by a wide margin. Only three planets fit (four collide: the neighbour chord is 25.5 modules against a 30-module planet OD),
// an 8-tooth sun is well below the 17-tooth undercut limit, and printed plastic fatigues far below its tensile figure.
// Lewis with Y ~ 0.25, three planets at a 1.25 load-sharing factor:
//
//   tau_out = sigma * b * m * Y * n_eff * (m * 8 / 2) * 9 * eta / 1000
//
// which lands around 3 N*m for m 1.0 / b 12 mm / 15 MPa and around 5 N*m for m 1.25.
// So the numbers below are the GEARBOX rating, not the motor's - retune them once the real module, face width and material are fixed.
//
// The joint itself needs about 3.6 N*m worst case (a foot 50 mm off the abduction axis under a
// 3 g landing), so there is margin, but not much.
LegActuatorConfigs::LegActuatorConfigs()
  //             v_cmd   v_no_load  tau_peak  tau_stall  tau_cont  gear
  : abduction (  600.0f,  1800.0f,    15.0f,    120.0f,     6.0f,   9.0f )
  , hip       ( 1500.0f,  2280.0f,     9.0f,     25.0f,     5.0f,   8.0f ) // 120 rpm = 720 deg/s nominal,  250 rpm = 1500 deg/s,  300 rpm = 1800 deg/s,  420 rpm = 2520 deg/s max
  , knee      ( 1500.0f,  2280.0f,     9.0f,     25.0f,     5.0f,   8.0f )
{
}


// Startup pose: the foot straight under the hip, at startup_stand_foot_m.z below the leg origin.
// With equal links L = 151 mm and the 60 mm hip offset, the planar hip-to-foot distance is d = |z| - 60, the knee bend is 2*acos(d / 2L),
// and BOTH the hip and the knee motor carry F * L * sin(bend / 2) - the knee motor sits in the hip and drives the absolute shin angle a2 = q1 + q2,
// so with the foot under the hip the thigh and the shin lean by the same angle and each motor holds one lever arm.
// At roughly 50 N per leg (22 kg robot), knees bent backward (q1 < 0: thigh leans back, q2 > 0):
//
//   z, mm    knee bend    q1 / q2, deg       torque per motor    to full extension
//   -300       75 deg     -37.4 / +74.7      4.6 N*m             62 mm   <- current: the same point as the jump's stand_pos
//   -320       61 deg     -30.6 / +61.2      3.8 N*m             42 mm
//   -330       53 deg     -26.6 / +53.2      3.4 N*m             32 mm
//   -340       44 deg     -22.0 / +44.0      2.8 N*m             22 mm
//
// The GIM6010-8 continuous rating is ~5 N*m: -300 is fine for tests on the stand, but a long HOLD on the floor sits close to it;
// -330 keeps the motors well inside it while the legs stay clearly bent.
RobotDogConfig::RobotDogConfig()
  // q0 > 0 swings the foot toward +y = to the right (see LegAxisSigns), so +q0 is INWARD for a left leg and OUTWARD for a right one.
  // Inward the body stops the leg at about 60 deg - the soft limit currently sits right at that stop.
  // Hip: q1 > 0 is forward. A front thigh can lean back only 60 deg, a rear one only 60 deg forward.
  //                       min       max
  : abduction_left  ( -105.0f,   60.0f )
  , abduction_right (  -60.0f,  105.0f )
  , hip_front       (  -60.0f,   90.0f )
  , hip_rear        (  -90.0f,   60.0f )
  , knee            ( -135.0f,  135.0f )

  , front_knee ( KneeBend::BACKWARD )
  , rear_knee  ( KneeBend::BACKWARD )

  , foot_radius_mm ( 28.0f )
  , startup_stand_foot_m ( 0.0f, 0.0f, -0.33f )

  , leg_origin_fl_mm (  304.0f, -178.5f, 380.0f )
  , leg_origin_fr_mm (  304.0f,  178.5f, 380.0f )
  , leg_origin_rl_mm ( -304.0f, -178.5f, 380.0f )
  , leg_origin_rr_mm ( -304.0f,  178.5f, 380.0f )

  , body_mass_kg      ( 22.0f )
  , gravity_ff_scale  (  1.0f )
  , gravity_ff_ramp_s (  1.0f )

  , com_x_mm ( 0.0f )
  , com_y_mm ( 0.0f )

  , gravity_ff_stance_ramp ( 0.15f )
{
  // leg_kinematics defaults already describe the current leg:
  // hip_offset (0, 0, -60) mm, thigh 151 mm, shin 139 mm,
  // joint axis signs (+1, +1, +1), knee backward.
}

LegJointConfigs RobotDogConfig::legJoints( DogLegId leg ) const
{
  const bool front = (leg == DogLegId::FrontLeft) || (leg == DogLegId::FrontRight);
  const bool left  = (leg == DogLegId::FrontLeft) || (leg == DogLegId::RearLeft);

  return LegJointConfigs(
      left  ? abduction_left : abduction_right
    , front ? hip_front      : hip_rear
    , knee
  );
}
