/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>  // for memcpy

#include "App/app_c_wrapper.h"
#include "Timer/cur_time_c.h"

#include "TestLcd/st7789.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
//extern FDCAN_HandleTypeDef* hfdcan2;


#define NODE 1
#define CMD_SET_AXIS_STATE 0x07
#define CMD_SET_CTRL_MODE  0x0B
#define CMD_SET_INPUT_VEL  0x0D

#define AXIS_STATE_IDLE                1
#define AXIS_STATE_CLOSED_LOOP_CONTROL 8

#define CONTROL_MODE_VELOCITY_CONTROL  2
#define INPUT_MODE_PASSTHROUGH         1



#if 0
FDCAN_TxHeaderTypeDef TxHeader;
FDCAN_RxHeaderTypeDef RxHeader;
uint8_t TxData[8];
uint8_t RxData[8];

// CAN команды из документации (раздел 4.1.2)
#define CMD_HEARTBEAT               0x001
#define CMD_STOP                    0x002
#define CMD_SET_AXIS_STATE          0x007
#define CMD_SET_CONTROLLER_MODE     0x00B
#define CMD_SET_INPUT_POS           0x00C
#define CMD_SET_INPUT_VEL           0x00D
#define CMD_SET_INPUT_TORQUE        0x00E
#define CMD_SET_LIMITS              0x00F
#define CMD_GET_ENCODER_ESTIMATES   0x009
#define CMD_CLEAR_ERRORS            0x018
#define CMD_SAVE_CONFIGURATION      0x01F

// Состояния оси (раздел 4.1.2)
#define AXIS_STATE_IDLE                      1
#define AXIS_STATE_CLOSED_LOOP_CONTROL       8
#define AXIS_STATE_ENCODER_OFFSET_CALIBRATION 7
#define AXIS_STATE_MOTOR_CALIBRATION         4

// Режимы управления
#define CONTROL_MODE_VELOCITY_CONTROL        2
#define CONTROL_MODE_POSITION_CONTROL        3
#define INPUT_MODE_POS_FILTER                3
#define INPUT_MODE_VEL_RAMP                  2

// Конфигурация
#define MOTOR_NODE_ID      0x01    // ID двигателя (по умолчанию 1)
//#define CAN_BAUD_RATE      500000 // 1 Мбит/с
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */


#if 0
void CAN_Init_Custom(void)
{
  // Настройка фильтра CAN (принимаем все сообщения)
  FDCAN_FilterTypeDef sFilterConfig;

  sFilterConfig.IdType = FDCAN_STANDARD_ID;
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_MASK;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  sFilterConfig.FilterID1 = 0x000;
  sFilterConfig.FilterID2 = 0x000;

  HAL_UART_Transmit( &huart4, (const uint8_t *)"01\r\n", 4, 1000 );

  if (HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_UART_Transmit( &huart4, (const uint8_t *)"02\r\n", 4, 1000 );

  // Настройка скорости CAN (1 Мбит/с)
  hfdcan2.Init.NominalPrescaler = 4;     // Для H743 при 200 MHz системной частоте
  hfdcan2.Init.NominalSyncJumpWidth = 1;
  hfdcan2.Init.NominalTimeSeg1 = 13;
  hfdcan2.Init.NominalTimeSeg2 = 2;

  // Переинициализация FDCAN с новыми настройками
  if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_UART_Transmit( &huart4, (const uint8_t *)"03\r\n", 4, 1000 );

  // Запуск CAN
  if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_UART_Transmit( &huart4, (const uint8_t *)"04\r\n", 4, 1000 );

  // Активация прерывания при получении сообщения
  if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_UART_Transmit( &huart4, (const uint8_t *)"05\r\n", 4, 1000 );
}

void CAN_SendFrame(uint32_t id, uint8_t* data, uint8_t len)
{
  TxHeader.Identifier = id;
  TxHeader.IdType = FDCAN_STANDARD_ID;
  TxHeader.TxFrameType = FDCAN_DATA_FRAME;
  TxHeader.DataLength = FDCAN_DLC_BYTES_8;
  TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
  TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
  TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  TxHeader.MessageMarker = 0;

  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, data) != HAL_OK)
  {
    Error_Handler();
  }

  // Небольшая задержка между сообщениями
  HAL_Delay(1);
}

void CAN_SendCommand(uint16_t cmd_id, uint8_t* data, uint8_t len)
{
  uint32_t can_id = (MOTOR_NODE_ID << 5) | cmd_id;
  CAN_SendFrame(can_id, data, len);
}

void FloatToBytes(float value, uint8_t* bytes)
{
  uint32_t int_value = *(uint32_t*)&value;
  bytes[0] = (int_value >> 0) & 0xFF;
  bytes[1] = (int_value >> 8) & 0xFF;
  bytes[2] = (int_value >> 16) & 0xFF;
  bytes[3] = (int_value >> 24) & 0xFF;
}

void Int32ToBytes(int32_t value, uint8_t* bytes)
{
  bytes[0] = (value >> 0) & 0xFF;
  bytes[1] = (value >> 8) & 0xFF;
  bytes[2] = (value >> 16) & 0xFF;
  bytes[3] = (value >> 24) & 0xFF;
}

void Int16ToBytes(int16_t value, uint8_t* bytes)
{
  bytes[0] = (value >> 0) & 0xFF;
  bytes[1] = (value >> 8) & 0xFF;
}

void Motor_Enable(void)
{
  uint8_t data[8] = {0};
  Int32ToBytes(AXIS_STATE_CLOSED_LOOP_CONTROL, data);
  CAN_SendCommand(CMD_SET_AXIS_STATE, data, 8);
}


void Motor_Disable(void)
{
  uint8_t data[8] = {0};
  Int32ToBytes(AXIS_STATE_IDLE, data);
  CAN_SendCommand(CMD_SET_AXIS_STATE, data, 8);
}

void Motor_Calibrate(void)
{
  uint8_t data[8] = {0};

  // Калибровка двигателя
  Int32ToBytes(AXIS_STATE_MOTOR_CALIBRATION, data);
  CAN_SendCommand(CMD_SET_AXIS_STATE, data, 8);
  HAL_UART_Transmit( &huart4, (const uint8_t *)"07\r\n", 4, 1000 );
  HAL_Delay(6000); // Ждем завершения калибровки

  // Калибровка энкодера
  Int32ToBytes(AXIS_STATE_ENCODER_OFFSET_CALIBRATION, data);
  CAN_SendCommand(CMD_SET_AXIS_STATE, data, 8);
  HAL_UART_Transmit( &huart4, (const uint8_t *)"08\r\n", 4, 1000 );
  HAL_Delay(6000); // Ждем завершения калибровки
}

void Motor_SetPosition(float position_rev, float vel_ff, float torque_ff)
{
  uint8_t data[8] = {0};

  // Установка режима позиционного управления
  uint8_t mode_data[8] = {0};
  mode_data[0] = CONTROL_MODE_POSITION_CONTROL;  // control_mode
  mode_data[4] = INPUT_MODE_POS_FILTER;          // input_mode
  CAN_SendCommand(CMD_SET_CONTROLLER_MODE, mode_data, 8);
  HAL_Delay(10);

  // Включение двигателя
  Motor_Enable();
  HAL_Delay(10);

  // Установка позиции
  FloatToBytes(position_rev, &data[0]);  // Input_Pos

  int16_t vel_ff_int = (int16_t)(vel_ff * 1000);  // масштабирование
  Int16ToBytes(vel_ff_int, &data[4]);    // Vel_FF

  int16_t torque_ff_int = (int16_t)(torque_ff * 1000);  // масштабирование
  Int16ToBytes(torque_ff_int, &data[6]); // Torque_FF

  CAN_SendCommand(CMD_SET_INPUT_POS, data, 8);
}

void Motor_SetVelocity(float velocity_rev_s, float torque_ff)
{
  uint8_t data[8] = {0};

  // Установка режима скоростного управления
  uint8_t mode_data[8] = {0};
  mode_data[0] = CONTROL_MODE_VELOCITY_CONTROL;  // control_mode
  mode_data[4] = INPUT_MODE_VEL_RAMP;            // input_mode
  CAN_SendCommand(CMD_SET_CONTROLLER_MODE, mode_data, 8);
  HAL_Delay(10);

  // Включение двигателя
  Motor_Enable();
  HAL_Delay(10);

  // Установка скорости
  FloatToBytes(velocity_rev_s, &data[0]);        // Input_Vel
  FloatToBytes(torque_ff, &data[4]);             // Torque_FF

  CAN_SendCommand(CMD_SET_INPUT_VEL, data, 8);
}

void Motor_SetTorque(float torque_nm)
{
  uint8_t data[8] = {0};
  FloatToBytes(torque_nm, data);
  CAN_SendCommand(CMD_SET_INPUT_TORQUE, data, 8);
}

void Motor_ClearErrors(void)
{
  uint8_t data[8] = {0};
  CAN_SendCommand(CMD_CLEAR_ERRORS, data, 8);
}

void Motor_SaveConfig(void)
{
  uint8_t data[8] = {0};
  CAN_SendCommand(CMD_SAVE_CONFIGURATION, data, 8);
  HAL_Delay(1000); // Ждем перезагрузки драйвера
}

void WaitForHeartbeat(void)
{
  // Простая реализация - можно расширить для обработки ответов
  HAL_Delay(100);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  HAL_UART_Transmit( &huart4, (const uint8_t *)"1\r\n", 3, 1000 );
  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
  {
    // Чтение сообщения
    if(HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
    {
      uint16_t cmd_id = RxHeader.Identifier & 0x1F;
      uint8_t node_id = (RxHeader.Identifier >> 5) & 0x3F;

      // Обработка ответов от двигателя
      switch(cmd_id)
      {
        case CMD_HEARTBEAT:
          // Heartbeat получен
          // RxData[4] содержит Axis_State
          break;

        case CMD_GET_ENCODER_ESTIMATES:
          // Данные энкодера получены
          // Можно извлечь позицию и скорость
          break;

        default:
          break;
      }
    }
  }
}
#endif

#if 0
#define NODE_ID  1

static inline uint16_t can_id(uint8_t node_id, uint8_t cmd_id) {
    return (uint16_t)((node_id << 5) | (cmd_id & 0x1F));
}

// Command IDs
#define CMD_SET_AXIS_STATE   0x07
#define CMD_SET_CTRL_MODE    0x0B
#define CMD_SET_INPUT_VEL    0x0D

// Axis states
#define AXIS_STATE_IDLE                 1
#define AXIS_STATE_CLOSED_LOOP_CONTROL  8

// Control / input modes (ODrive enums)
#define CONTROL_MODE_VELOCITY_CONTROL   2
#define INPUT_MODE_PASSTHROUGH          1  // самый простой

static void pack_u32_le(uint8_t *dst, uint32_t v) {
    dst[0] = (uint8_t)(v);
    dst[1] = (uint8_t)(v >> 8);
    dst[2] = (uint8_t)(v >> 16);
    dst[3] = (uint8_t)(v >> 24);
}
static void pack_f32_le(uint8_t *dst, float f) {
    // STM32 little-endian, IEEE754 float
    memcpy(dst, &f, 4);
}

static HAL_StatusTypeDef can_send(uint16_t id, const uint8_t *data, uint8_t dlc_bytes) {
    FDCAN_TxHeaderTypeDef txh = {0};
    txh.Identifier = id;
    txh.IdType = FDCAN_STANDARD_ID;
    txh.TxFrameType = FDCAN_DATA_FRAME;
    txh.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    txh.BitRateSwitch = FDCAN_BRS_OFF;
    txh.FDFormat = FDCAN_CLASSIC_CAN;
    txh.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    txh.MessageMarker = 0;

    // DLC
    switch (dlc_bytes) {
        case 0: txh.DataLength = FDCAN_DLC_BYTES_0; break;
        case 4: txh.DataLength = FDCAN_DLC_BYTES_4; break;
        case 8: txh.DataLength = FDCAN_DLC_BYTES_8; break;
        default: return HAL_ERROR;
    }

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &txh, (uint8_t*)data);
}

static void fdcan_init_minimal(void)
{
  HAL_UART_Transmit( &huart4, (const uint8_t *)"01\r\n", 4, 1000 );

  // Фильтр: принимать всё (чтобы потом можно было слушать heartbeat/encoder при желании)
  FDCAN_FilterTypeDef sFilterConfig = {0};
  sFilterConfig.IdType = FDCAN_STANDARD_ID;
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_MASK;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  sFilterConfig.FilterID1 = 0x000;  // ID
  sFilterConfig.FilterID2 = 0x000;  // Mask 0 => accept all
  HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig);

  HAL_UART_Transmit( &huart4, (const uint8_t *)"02\r\n", 4, 1000 );

  // Запуск
  HAL_FDCAN_Start(&hfdcan2);

  HAL_UART_Transmit( &huart4, (const uint8_t *)"03\r\n", 4, 1000 );

}
#endif


static void fdcan_accept_all_start(void)
{
  HAL_UART_Transmit( &huart4, (const uint8_t *)"00\r\n", 4, 1000 );

  // 1) Accept-all filter for Standard IDs into FIFO0
  FDCAN_FilterTypeDef f = {0};
  f.IdType = FDCAN_STANDARD_ID;
  f.FilterIndex = 0;
  f.FilterType = FDCAN_FILTER_MASK;
  f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  f.FilterID1 = 0x000;   // ID
  f.FilterID2 = 0x000;   // MASK 0 => accept all
  HAL_FDCAN_ConfigFilter(&hfdcan2, &f);

  // 2) Start FDCAN
  HAL_FDCAN_Start(&hfdcan2);
  HAL_UART_Transmit( &huart4, (const uint8_t *)"01\r\n", 4, 1000 );
}

static void dump_one_rx(void)
{
  //HAL_UART_Transmit( &huart4, (const uint8_t *)"02\r\n", 4, 1000 );
  if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan2, FDCAN_RX_FIFO0) == 0)
      return;

  FDCAN_RxHeaderTypeDef rxh;
  uint8_t data[8] = {0};

  if (HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO0, &rxh, data) != HAL_OK)
      return;


  char buf[200];
  uint8_t cmd_id  = (uint8_t)(rxh.Identifier & 0x1F);
  uint8_t node_id = (uint8_t)(rxh.Identifier >> 5);

  if (node_id == 1 && cmd_id == 0x09)
  {
    float pos, vel;
    memcpy(&pos, &data[0], 4);
    memcpy(&vel, &data[4], 4);
    snprintf(buf, 200, "  Encoder: pos=%.3f turns, vel=%.4f turns/s\r\n", pos, vel);
  } else
  if (node_id == 1 && cmd_id == 0x01)
  {
    uint32_t axis_err = (uint32_t)data[0] | ((uint32_t)data[1]<<8) | ((uint32_t)data[2]<<16) | ((uint32_t)data[3]<<24);
    uint8_t axis_state = data[4];
    snprintf(buf, 200, "  HB: state=%u axis_err=0x%08lX\r\n", axis_state, axis_err);
  } else
  {
    snprintf(buf, 200, "RX ID=0x%03lX  DATA=%02X %02X %02X %02X %02X %02X %02X %02X\r\n",
           rxh.Identifier,
           data[0],data[1],data[2],data[3],data[4],data[5],data[6],data[7]);

  }

  int len = strlen(buf);
  HAL_UART_Transmit( &huart4, (const uint8_t *)buf, len, 1000 );
}


static inline uint16_t can_id(uint8_t node_id, uint8_t cmd_id)
{
  return (uint16_t)((node_id << 5) | (cmd_id & 0x1F));
}

static HAL_StatusTypeDef can_send_std(uint16_t id, const uint8_t *data, uint8_t len)
{
  FDCAN_TxHeaderTypeDef txh = {0};
  txh.Identifier = id;
  txh.IdType = FDCAN_STANDARD_ID;
  txh.TxFrameType = FDCAN_DATA_FRAME;
  txh.FDFormat = FDCAN_CLASSIC_CAN;
  txh.BitRateSwitch = FDCAN_BRS_OFF;
  txh.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  txh.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

  txh.DataLength = (len == 8) ? FDCAN_DLC_BYTES_8 :
                   (len == 4) ? FDCAN_DLC_BYTES_4 :
                               FDCAN_DLC_BYTES_0;

  return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &txh, (uint8_t*)data);
}

static void pack_u32_le(uint8_t *dst, uint32_t v)
{
  dst[0]=(uint8_t)v; dst[1]=(uint8_t)(v>>8); dst[2]=(uint8_t)(v>>16); dst[3]=(uint8_t)(v>>24);
}

static void pack_f32_le(uint8_t *dst, float f)
{
  memcpy(dst, &f, 4);
}

static void odrive_set_vel(uint8_t node, float vel, float torque_ff)
{
  uint8_t b[8];
  pack_f32_le(&b[0], vel);
  pack_f32_le(&b[4], torque_ff);
  can_send_std(can_id(node, CMD_SET_INPUT_VEL), b, 8);
}



/*
void CAN_Init_Custom(void);
void CAN_SendFrame(uint32_t id, uint8_t* data, uint8_t len);
void CAN_SendCommand(uint16_t cmd_id, uint8_t* data, uint8_t len);
void FloatToBytes(float value, uint8_t* bytes);
void Int32ToBytes(int32_t value, uint8_t* bytes);
void Int16ToBytes(int16_t value, uint8_t* bytes);

void Motor_Enable(void);
void Motor_Disable(void);
void Motor_Calibrate(void);
void Motor_SetPosition(float position_rev, float vel_ff, float torque_ff);
void Motor_SetVelocity(float velocity_rev_s, float torque_ff);
void Motor_SetTorque(float torque_nm);
void Motor_ClearErrors(void);
void Motor_SaveConfig(void);

void WaitForHeartbeat(void);
*/

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

inline void HAL_TIM_PeriodElapsedCallback( TIM_HandleTypeDef * htim )
{
  if ( htim->Instance == TIM3 )
  {
    incMillisecondOnInterrupt();
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  SCB_EnableDCache();

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  SCB->SHCSR |= SCB_SHCSR_BUSFAULTENA_Msk
             |  SCB_SHCSR_MEMFAULTENA_Msk
             |  SCB_SHCSR_USGFAULTENA_Msk;
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI2_Init();
  MX_TIM3_Init();
  MX_UART4_Init();
  MX_FDCAN2_Init();
  MX_SPI3_Init();
  /* USER CODE BEGIN 2 */

  HAL_UART_Transmit( &huart4, (const uint8_t *)"-------------------- APP START --------------------\r\n", 53, 1000 );

  initUsTimer( TIM3 );

  HAL_TIM_Base_Start_IT( &htim3 );


#if 1
  fdcan_accept_all_start();

  uint8_t b[8];

  // ctrl mode = velocity + passthrough
  pack_u32_le(&b[0], CONTROL_MODE_VELOCITY_CONTROL);
  pack_u32_le(&b[4], INPUT_MODE_PASSTHROUGH);
  can_send_std(can_id(NODE, CMD_SET_CTRL_MODE), b, 8);
  HAL_Delay(50);

  // closed loop
  pack_u32_le(&b[0], AXIS_STATE_CLOSED_LOOP_CONTROL);
  can_send_std(can_id(NODE, CMD_SET_AXIS_STATE), b, 4);
  HAL_Delay(200);

  // velocity 50Hz 3 sec
  uint32_t t0 = HAL_GetTick();
  //while (HAL_GetTick() - t0 < 3000)
  while (1)
  {
    uint32_t t = HAL_GetTick();
    uint32_t dt = t - t0;
    if ( dt >= 5000 )
      break;


    //uint8_t b[8];
    //pack_f32_le(&b[0], vel);
    //pack_f32_le(&b[4], torque_ff);
    //can_send_std(can_id(node, CMD_SET_INPUT_VEL), b, 8);

    float k = dt / 1000.0f;
    if ( k > 2.5f )
      k = 5.0f - k;

    float vel = k * 3.0f;

    //pack_f32_le(&b[0], 2.0f);   // turns/s, начни с 1..2
    //pack_f32_le(&b[4], 0.0f);   // torque_ff
    //can_send_std(can_id(NODE, CMD_SET_INPUT_VEL), b, 8);

    odrive_set_vel(1, vel, 0.0f);
    HAL_Delay(20);

    dump_one_rx();
  }

  // stop
  pack_f32_le(&b[0], 0.0f);
  pack_f32_le(&b[4], 0.0f);
  for (int i = 0; i < 5; i++) {
      can_send_std(can_id(NODE, CMD_SET_INPUT_VEL), b, 8);
      HAL_Delay(20);
  }

  // idle
  pack_u32_le(&b[0], AXIS_STATE_IDLE);
  can_send_std(can_id(NODE, CMD_SET_AXIS_STATE), b, 4);
/*
  while (1)
  {
    dump_one_rx();
    HAL_Delay(1000);
  }
*/
#endif


#if 0
  fdcan_init_minimal();

  uint8_t buf[8];

  // 1) Set controller mode: VELOCITY_CONTROL + PASSTHROUGH
  pack_u32_le(&buf[0], CONTROL_MODE_VELOCITY_CONTROL);
  pack_u32_le(&buf[4], INPUT_MODE_PASSTHROUGH);
  can_send(can_id(NODE_ID, CMD_SET_CTRL_MODE), buf, 8);

  HAL_UART_Transmit( &huart4, (const uint8_t *)"03\r\n", 4, 1000 );
  HAL_Delay(50);

  // 2) Axis state -> CLOSED_LOOP_CONTROL
  pack_u32_le(&buf[0], AXIS_STATE_CLOSED_LOOP_CONTROL);
  can_send(can_id(NODE_ID, CMD_SET_AXIS_STATE), buf, 4);

  HAL_UART_Transmit( &huart4, (const uint8_t *)"04\r\n", 4, 1000 );
  HAL_Delay(200);

  // 3) Крутим: периодически обновляем vel (как ты делал в Python 50 Гц)
  const float vel = 1.0f;      // turns/s (начни с 0.5..1.0)
  const float torque_ff = 0.0f;

  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < 3000)  // 3 секунды
  {
   pack_f32_le(&buf[0], vel);
   pack_f32_le(&buf[4], torque_ff);
   can_send(can_id(NODE_ID, CMD_SET_INPUT_VEL), buf, 8);
   HAL_Delay(20); // 50 Hz
  }

  HAL_UART_Transmit( &huart4, (const uint8_t *)"05\r\n", 4, 1000 );

  // stop
  pack_f32_le(&buf[0], 0.0f);
  pack_f32_le(&buf[4], 0.0f);
  for (int i = 0; i < 5; i++)
  {
     can_send(can_id(NODE_ID, CMD_SET_INPUT_VEL), buf, 8);
     HAL_Delay(20);
  }

  HAL_UART_Transmit( &huart4, (const uint8_t *)"06\r\n", 4, 1000 );

  // idle
  pack_u32_le(&buf[0], AXIS_STATE_IDLE);
  can_send(can_id(NODE_ID, CMD_SET_AXIS_STATE), buf, 4);

  HAL_UART_Transmit( &huart4, (const uint8_t *)"07\r\n", 4, 1000 );

#endif

#if 0
  //hfdcan2 = &hfdcan2;
  CAN_Init_Custom();

  // Даем время на инициализацию
  HAL_Delay(1000);

  // Очистка ошибок
  Motor_ClearErrors();
  HAL_UART_Transmit( &huart4, (const uint8_t *)"06\r\n", 4, 1000 );
  HAL_Delay(100);

  // Калибровка двигателя (раскомментировать при первом запуске)
  //Motor_Calibrate();
  //HAL_Delay(100);

  // Включение двигателя
  Motor_Enable();
  HAL_UART_Transmit( &huart4, (const uint8_t *)"09\r\n", 4, 1000 );
  HAL_Delay(100);

  // Пример: вращение на 1 оборот
  Motor_SetPosition(1.0f, 0.0f, 0.0f); // 1 оборот
  HAL_UART_Transmit( &huart4, (const uint8_t *)"10\r\n", 4, 1000 );
  HAL_Delay(3000);

  // Вращение в обратную сторону
  Motor_SetPosition(-1.0f, 0.0f, 0.0f); // -1 оборот
  HAL_UART_Transmit( &huart4, (const uint8_t *)"11\r\n", 4, 1000 );
  HAL_Delay(3000);

  // Пример управления скоростью
  Motor_SetVelocity(2.0f, 0.0f); // 2 об/с = 120 об/мин
  HAL_Delay(2000);

  // Остановка
  Motor_SetVelocity(0.0f, 0.0f);
  HAL_Delay(500);

  // Выключение двигателя
  Motor_Disable();

  while (1)
  {
    Motor_Enable();
    HAL_Delay(100);

    for(int i = 0; i < 3; i++)
    {
      Motor_SetPosition(2.0f, 0.0f, 0.0f); // 2 оборота
      HAL_Delay(2000);

      Motor_SetPosition(-2.0f, 0.0f, 0.0f); // -2 оборота
      HAL_Delay(2000);
    }

    Motor_Disable();
    HAL_Delay(5000); // Пауза 5 секунд
  }
#endif


#if 0
  ST7789_Init();
  ST7789_Test();

  while(1)
    ;
#endif

  initApp(
      &hspi2,
      &hspi3,
      &huart4
      );
  logString( "initApp finished" );

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  runApp();

  while (1)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    HAL_Delay( 200 );
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_Delay( 200 );
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
