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

#include "App/app_c_wrapper.h"
#include "Timer/cur_time_c.h"
#include "Dbg/dbg_c.h"
#include <stdio.h>
#include <string.h>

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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

volatile uint32_t rx_frames_by_bus[2] = { 0, 0 };


void HAL_TIM_PeriodElapsedCallback( TIM_HandleTypeDef * htim )
{
  if ( htim->Instance == TIM3 )
  {
    incMillisecondOnInterrupt();
  }
}


const uint8_t CMD_HEARTBEAT             = 0x01;
const uint8_t CMD_GET_ERROR             = 0x03;   // ODrive 0.5 protocol: Motor_Error (genuine 0.6: Active_Errors, Disarm_Reason) - diagnostics only
const uint8_t CMD_GET_ENCODER_ERROR     = 0x04;   // ODrive 0.5 protocol: Encoder_Error                                           - diagnostics only
const uint8_t CMD_GET_ENCODER_COUNT     = 0x0A;   // ODrive 0.5 protocol: Shadow_Count, Count_in_CPR (i32, i32)                   - diagnostics only
const uint8_t CMD_SET_AXIS_STATE        = 0x07;
const uint8_t CMD_GET_ENCODER_ESTIMATES = 0x09;
const uint8_t CMD_SET_CONTROLLER_MODE   = 0x0B;
const uint8_t CMD_SET_INPUT_POS         = 0x0C;
const uint8_t CMD_SET_INPUT_VEL         = 0x0D;
const uint8_t CMD_SET_INPUT_TORQUE      = 0x0E;
const uint8_t CMD_SET_LIMITS            = 0x0F;
const uint8_t CMD_GET_IQ                = 0x14;   // Iq_Setpoint, Iq_Measured (f32, f32)
const uint8_t CMD_TEMPERATURE           = 0x15;   // FET_Temp (f32), Motor_Temp (f32)  - ONLY for GIM6010 (version 0.6.0)
const uint8_t CMD_BUS_VOLTAGE_CURRENT   = 0x17;
const uint8_t CMD_CLEAR_ERRORS          = 0x18;

//#define LOGS_IN_RX_CALLBACK

void HAL_FDCAN_RxFifo0Callback( FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs )
{
  uint8_t bus = (hfdcan->Instance == FDCAN1) ? 0 : 1;
  CanStatistics * stat = &can_statistics[bus];

  ++stat->rx_irq_count;

#ifdef LOGS_IN_RX_CALLBACK
  //logC_simple( "1\r\n", 3 );
#endif

  // HAL hands the FIFO-level flags to THIS callback (they are part of FDCAN_RX_FIFO0_MASK), never to HAL_FDCAN_ErrorStatusCallback():
  // counted there, "FIFO full" and "message lost" stayed at zero whatever happened.
  if ( RxFifo0ITs & FDCAN_IT_RX_FIFO0_FULL         ) ++stat->it_fifo_full;
  if ( RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST ) ++stat->it_msg_lost;

  // No early return when NEW_MESSAGE is not among the flags: after "full" / "message lost" the FIFO has to be emptied all the same.
  //if ( !(RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) )
  //  return;

#ifdef LOGS_IN_RX_CALLBACK
  //logC_simple( "22\r\n", 4 );
#endif

  // Чтение сообщения
  FDCAN_RxHeaderTypeDef header;
  uint8_t data[8];

#ifdef LOGS_IN_RX_CALLBACK
  char buf[100];
#endif

  // The fill level is checked first: HAL_FDCAN_GetRxMessage() on an EMPTY FIFO returns an error AND sets
  // ErrorCode |= HAL_FDCAN_ERROR_FIFO_EMPTY - and with a non-zero ErrorCode HAL calls HAL_FDCAN_ErrorCallback() at the end of every interrupt.
  while ( HAL_FDCAN_GetRxFifoFillLevel( hfdcan, FDCAN_RX_FIFO0 ) > 0
       && HAL_FDCAN_GetRxMessage( hfdcan, FDCAN_RX_FIFO0, &header, data ) == HAL_OK )
  {
    ++rx_frames_by_bus[bus];
    ++stat->rx_frame_count;

    //logC_simple( "333\r\n", 5 );
#ifdef LOGS_IN_RX_CALLBACK
    //logC( "it %lx rx %lu dl %lx\r\n", header.IdType, header.RxFrameType, header.DataLength );
#endif

    if ( header.IdType      != FDCAN_STANDARD_ID
      || header.RxFrameType != FDCAN_DATA_FRAME )
    {
      ++stat->rx_ignored_count;
      continue;
    }

    if ( header.DataLength != FDCAN_DLC_BYTES_8 )
    {
      ++stat->rx_bad_len_count;
      continue;
    }

    uint8_t cmd_id  = (uint8_t)(header.Identifier & 0x1F);
    uint8_t node_id = (uint8_t)(header.Identifier >> 5);
    uint8_t motor_id = motorSlot( bus, node_id );

#ifdef LOGS_IN_RX_CALLBACK
    //logC( "cmd_id %d  node_id %d\r\n", cmd_id, node_id );
#endif

    if ( motor_id >= MOTORS_COUNT )
    {
      ++stat->rx_motor_bad_id;
      continue;
    }

    uint32_t now = HAL_GetTick();
    stat->last_rx_tick = now;

    MotorState * motor = motors + motor_id;

    switch( cmd_id )
    {
    case CMD_HEARTBEAT:
      {
        ++stat->rx_heartbeats_count;
        //uint32_t err;
        motor->heartbeat.last_t = now;
        memcpy( &motor->heartbeat.axis_error, &data[0], 4 );

        //motor->heartbeat.axis_error = *(uint32_t*)(&data[0]);
        //motor->heartbeat.axis_error = err;
        motor->heartbeat.axis_state = data[4];
        memcpy( motor->heartbeat.extra, &data[5], 3 );
        //motor->heartbeat.is_valid = true;

#ifdef LOGS_IN_RX_CALLBACK
        if ( bus == 1 )
          logC( "bus %d  cmd_id %d  node_id %d  motor_id %d  err %ld  state %d\r\n", bus, cmd_id, node_id, motor_id, motor->heartbeat.axis_error, motor->heartbeat.axis_state );
#endif
      }
      break;

    case CMD_GET_ENCODER_ESTIMATES:
      {
        ++stat->rx_encoder_estimates_count;
        //float pos, vel;
        motor->encoder.last_t = now;
        memcpy( &motor->encoder.pos, &data[0], 4 );
        memcpy( &motor->encoder.vel, &data[4], 4 );

        //motor->encoder.pos = pos;
        //motor->encoder.vel = vel;
        //motor->encoder.pos = *(float*)(&data[0]);
        //motor->encoder.vel = *(float*)(&data[4]);
        //motor->encoder.is_valid = true;
      }
      break;

    case CMD_BUS_VOLTAGE_CURRENT:
      {
        ++stat->rx_volage_current_count;
        //float vbus, ibus;
        motor->bus.last_t = now;
        memcpy( &motor->bus.voltage, &data[0], 4 );
        memcpy( &motor->bus.current, &data[4], 4 );
        //motor->bus.voltage = vbus;
        //motor->bus.current = ibus;
      }
      break;

    case CMD_GET_IQ:
      {
        ++stat->rx_iq_count;
        //float iq_set, iq_meas;
        motor->iq.last_t = now;
        memcpy( &motor->iq.setpoint, &data[0], 4 );
        memcpy( &motor->iq.measured, &data[4], 4 );
        //motor->iq.setpoint = iq_set;
        //motor->iq.measured = iq_meas;
      }
      break;
    // Answers to the read-only diagnostic requests (Gim6010::requestDiagnostics()): kept raw, decoded on the C++ side.
    case CMD_GET_ERROR:
    case CMD_GET_ENCODER_ERROR:
    case CMD_GET_ENCODER_COUNT:
      {
        const int r = ( cmd_id == CMD_GET_ERROR )         ? DRIVE_REPLY_GET_ERROR
                    : ( cmd_id == CMD_GET_ENCODER_ERROR ) ? DRIVE_REPLY_GET_ENCODER_ERROR
                    :                                       DRIVE_REPLY_GET_ENCODER_COUNT;
        motor->reply[r].last_t = now;
        memcpy( motor->reply[r].data, data, 8 );
      }
      break;

/*
    case CMD_GET_TEMPERATURE: // only for GIM6010! with version 0.6.0 (vs 0.5.6 in ODrive 3.6)
      {
        float fet, mot;
        memcpy( &fet, &data[0], 4 );
        memcpy( &mot, &data[4], 4 );
        motor->temp.last_t    = now;
        motor->temp.fet_deg   = fet;
        motor->temp.motor_deg = mot;
      }
      break;
*/
    default:
      break;
    }
  }
}


// HAL passes only three flags here (FDCAN_ERROR_STATUS_MASK): error warning, error passive, bus-off.
// FIFO full / message lost arrive in HAL_FDCAN_RxFifo0Callback(), the protocol errors - in HAL_FDCAN_ErrorCallback().
void HAL_FDCAN_ErrorStatusCallback( FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs )
{
  CanStatistics * stat = &can_statistics[ (hfdcan->Instance == FDCAN1) ? 0 : 1 ];

  if ( ErrorStatusITs & FDCAN_IT_ERROR_WARNING ) ++stat->it_error_warning;
  if ( ErrorStatusITs & FDCAN_IT_ERROR_PASSIVE ) ++stat->it_error_passive;
  if ( ErrorStatusITs & FDCAN_IT_BUS_OFF       ) ++stat->it_bus_off;
}

void HAL_FDCAN_ErrorCallback( FDCAN_HandleTypeDef *hfdcan )
{
  CanStatistics * stat = &can_statistics[ (hfdcan->Instance == FDCAN1) ? 0 : 1 ];

  // HAL only ever ORs bits into ErrorCode, and calls this callback for as long as it is non-zero - i.e. on EVERY later interrupt.
  // Take the bits and clear them: one error is then reported once.
  uint32_t err_code = hfdcan->ErrorCode;
  hfdcan->ErrorCode = HAL_FDCAN_ERROR_NONE;

  if ( err_code == HAL_FDCAN_ERROR_NONE )
    return;

  // The protocol errors (PEA / PED) come this way, as bits of ErrorCode.
  if ( err_code & HAL_FDCAN_ERROR_PROTOCOL_ARBT ) ++stat->it_arb_protocol;
  if ( err_code & HAL_FDCAN_ERROR_PROTOCOL_DATA ) ++stat->it_data_protocol;

  for ( uint8_t i = 0; i < HAL_ERROR_CODES_TO_SAVE_COUNT; ++i )
  {
    if ( stat->hal_error_code[i] == 0ULL )
    {
      stat->hal_error_code[i] = err_code;
      stat->hal_error_code_count[i] = 1;
      return;
    }
    if ( stat->hal_error_code[i] == err_code )
    {
      stat->hal_error_code_count[i]++;
      return;
    }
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
  SCB_EnableICache();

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
  MX_FDCAN1_Init();
  /* USER CODE BEGIN 2 */

  HAL_UART_Transmit( &huart4, (const uint8_t *)"\r\n\r\n", 4, 1000 );
  HAL_UART_Transmit( &huart4, (const uint8_t *)"---------------------------------------------------\r\n", 53, 1000 );
  HAL_UART_Transmit( &huart4, (const uint8_t *)"-------------------- APP START --------------------\r\n", 53, 1000 );

  initUsTimer( TIM3 );
  initCycleCounter();

  HAL_TIM_Base_Start_IT( &htim3 );
/*
  HAL_FDCAN_ActivateNotification(
    &hfdcan1,
    FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
    FDCAN_IT_RX_FIFO0_FULL |
    FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
    FDCAN_IT_ERROR_WARNING |
    FDCAN_IT_ERROR_PASSIVE |
    FDCAN_IT_BUS_OFF |
    FDCAN_IT_ARB_PROTOCOL_ERROR |
    FDCAN_IT_DATA_PROTOCOL_ERROR,
    0
  );

  HAL_FDCAN_ActivateNotification(
    &hfdcan2,
    FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
    FDCAN_IT_RX_FIFO0_FULL |
    FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
    FDCAN_IT_ERROR_WARNING |
    FDCAN_IT_ERROR_PASSIVE |
    FDCAN_IT_BUS_OFF |
    FDCAN_IT_ARB_PROTOCOL_ERROR |
    FDCAN_IT_DATA_PROTOCOL_ERROR,
    0
  );
*/
  initApp(
      &hspi2,
      &hspi3,
      &hfdcan1,
      &hfdcan2,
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
