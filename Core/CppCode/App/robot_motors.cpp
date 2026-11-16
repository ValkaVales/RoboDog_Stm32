#include "robot_motors.h"


void listRobotMotors( RobotDog& robot, RobotMotor out[MOTORS_COUNT] )
{
  static const char* const NAMES[MOTORS_COUNT] = {
    "FL_A", "FL_H", "FL_K", "FR_A", "FR_H", "FR_K",
    "RL_A", "RL_H", "RL_K", "RR_A", "RR_H", "RR_K"
  };

  RobotDog_Leg* const legs[LEGS_COUNT] = { &robot.legFL(), &robot.legFR(), &robot.legRL(), &robot.legRR() };

  for ( int leg = 0; leg < LEGS_COUNT; ++leg )
  {
    LegActuators& a = legs[leg]->motors();

    RobotMotor* m = &out[leg * 3];

    m[0].drive = &a.abduction();  m[0].kt_nm_per_a = (float)a.abductionKtNmPerA();  m[0].cont_torque_nm = (float)a.abductionConfig().cont_torque_nm;
    m[1].drive = &a.hip();        m[1].kt_nm_per_a = (float)a.hipKtNmPerA();        m[1].cont_torque_nm = (float)a.hipConfig().cont_torque_nm;
    m[2].drive = &a.knee();       m[2].kt_nm_per_a = (float)a.kneeKtNmPerA();       m[2].cont_torque_nm = (float)a.kneeConfig().cont_torque_nm;

    for ( int j = 0; j < 3; ++j )
      m[j].name = NAMES[leg * 3 + j];
  }
}
