#pragma once


const float MOTOR0_MAX_VELOCITY_DEG_S = 100.0f;
const float MOTOR1_MAX_VELOCITY_DEG_S = 120.0f; // 120 - nominal, 420 - maximum (with max voltage, without load)
const float MOTOR2_MAX_VELOCITY_DEG_S = 120.0f;

const float MOTOR0_MAX_OUTPUT_TORQUE_NM = 10.0f;
const float MOTOR1_MAX_OUTPUT_TORQUE_NM =  5.0f;
const float MOTOR2_MAX_OUTPUT_TORQUE_NM =  5.0f;

const float MIN_POS0 =  -108.0f;
const float MAX_POS0 =   105.0f;

const float MIN_POS1 =  -90.0f;//-50;
const float MAX_POS1 =   60.0f;//100;

const float MIN_POS2 = -130.0f;//-130;// -90;
const float MAX_POS2 =  130.0f;//130;//100;

