/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "usbd_cdc_if.h"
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
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
#define MOTOR_COMMAND_MAX       1000

#define ENCODER_SAMPLE_MS       50U
#define TELEMETRY_PERIOD_MS     100U
#define COMMAND_TIMEOUT_MS      500U

/*
 * Пока 0.
 * После калибровки сюда поставим реальное
 * число counts на один оборот колеса.
 */
#define ENCODER_CPR             2464

/*
 * Если при движении вперед encoder_delta отрицательный,
 * поменять на -1.
 */
#define ENCODER_DIRECTION       1


static uint16_t encoder_prev = 0;

static int16_t encoder_delta = 0;
static int32_t encoder_position = 0;

static int32_t encoder_cps = 0;

/* RPM * 10:
 * 734 означает 73.4 RPM
 */
static int32_t encoder_rpm_x10_raw = 0;
static int32_t encoder_rpm_x10 = 0;

static int16_t motor_command = 0;


static uint32_t last_encoder_ms = 0;
static uint32_t last_telemetry_ms = 0;
static uint32_t last_command_ms = 0;


static char usb_buffer[128];


extern volatile uint8_t usb_command_ready;
extern char usb_command[64];

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static int16_t ClampMotorCommand(int value)
{
    if (value > MOTOR_COMMAND_MAX)
    {
        return MOTOR_COMMAND_MAX;
    }

    if (value < -MOTOR_COMMAND_MAX)
    {
        return -MOTOR_COMMAND_MAX;
    }

    return (int16_t)value;
}


static void Motor_Set(int16_t command)
{
    command = ClampMotorCommand(command);

    uint32_t arr =
        __HAL_TIM_GET_AUTORELOAD(&htim1);

    uint32_t magnitude;

    if (command >= 0)
    {
        magnitude = (uint32_t)command;
    }
    else
    {
        magnitude = (uint32_t)(-command);
    }

    uint32_t pwm =
        (magnitude * arr) /
        MOTOR_COMMAND_MAX;

    if (command > 0)
    {
        /*
         * Forward:
         *
         * IN1 = PWM
         * IN2 = LOW
         */

        __HAL_TIM_SET_COMPARE(
            &htim1,
            TIM_CHANNEL_1,
            pwm
        );

        __HAL_TIM_SET_COMPARE(
            &htim1,
            TIM_CHANNEL_2,
            0
        );
    }
    else if (command < 0)
    {
        /*
         * Reverse:
         *
         * IN1 = LOW
         * IN2 = PWM
         */

        __HAL_TIM_SET_COMPARE(
            &htim1,
            TIM_CHANNEL_1,
            0
        );

        __HAL_TIM_SET_COMPARE(
            &htim1,
            TIM_CHANNEL_2,
            pwm
        );
    }
    else
    {
        /*
         * Coast / stop
         */

        __HAL_TIM_SET_COMPARE(
            &htim1,
            TIM_CHANNEL_1,
            0
        );

        __HAL_TIM_SET_COMPARE(
            &htim1,
            TIM_CHANNEL_2,
            0
        );
    }

    motor_command = command;
}
static void ProcessUsbCommand(const char *command)
{
    int value;

    if (sscanf(command, "M %d", &value) == 1)
    {
        Motor_Set(
            ClampMotorCommand(value)
        );

        last_command_ms = HAL_GetTick();

        return;
    }

    if (strcmp(command, "STOP") == 0)
    {
        Motor_Set(0);

        last_command_ms = HAL_GetTick();

        return;
    }

    if (strcmp(command, "ZERO") == 0)
    {
        Motor_Set(0);

        __HAL_TIM_SET_COUNTER(
            &htim4,
            0
        );

        encoder_prev = 0;
        encoder_delta = 0;
        encoder_position = 0;
        encoder_cps = 0;
        encoder_rpm_x10_raw = 0;
        encoder_rpm_x10 = 0;

        return;
    }
}
static void Encoder_Update(uint32_t dt_ms)
{
    uint16_t encoder_now =
        (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);

    encoder_delta =
        (int16_t)(encoder_now - encoder_prev);

    encoder_prev = encoder_now;

    encoder_delta *= ENCODER_DIRECTION;

    encoder_position += encoder_delta;


    /*
     * Counts per second
     */

    encoder_cps =
        ((int32_t)encoder_delta * 1000L) /
        (int32_t)dt_ms;


#if ENCODER_CPR > 0

    /*
     * RPM × 10
     *
     * rpm =
     * delta / CPR * 60000 / dt_ms
     */

    int64_t numerator =
        (int64_t)encoder_delta * 600000LL;

    int64_t denominator =
        (int64_t)ENCODER_CPR *
        (int64_t)dt_ms;

    encoder_rpm_x10_raw =
        (int32_t)(
            numerator /
            denominator
        );

    /*
     * Простой low-pass:
     *
     * filtered += (raw - filtered) / 4
     */

    encoder_rpm_x10 +=
        (
            encoder_rpm_x10_raw -
            encoder_rpm_x10
        ) / 4;

#else

    encoder_rpm_x10_raw = 0;
    encoder_rpm_x10 = 0;

#endif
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

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM4_Init();
  MX_USB_DEVICE_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */

//  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
  HAL_TIM_PWM_Start(
      &htim1,
      TIM_CHANNEL_1
  );

  HAL_TIM_PWM_Start(
      &htim1,
      TIM_CHANNEL_2
  );


  Motor_Set(0);


  HAL_TIM_Encoder_Start(
      &htim4,
      TIM_CHANNEL_ALL
  );


  uint32_t now = HAL_GetTick();

  last_encoder_ms = now;
  last_telemetry_ms = now;
  last_command_ms = now;

  __HAL_TIM_SET_COUNTER(&htim4, 0);

  encoder_prev = 0;


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      uint32_t now =
          HAL_GetTick();


      /*
       * -------------------------
       * USB commands
       * -------------------------
       */

      if (usb_command_ready)
      {
          char command[64];

          __disable_irq();

          memcpy(
              command,
              usb_command,
              sizeof(command)
          );

          command[sizeof(command) - 1] =
              '\0';

          usb_command_ready = 0;

          __enable_irq();


          ProcessUsbCommand(command);
      }


      /*
       * -------------------------
       * Command watchdog
       * -------------------------
       */

      if (
          motor_command != 0 &&
          (now - last_command_ms)
              >= COMMAND_TIMEOUT_MS
      )
      {
          Motor_Set(0);
      }


      /*
       * -------------------------
       * Encoder
       * -------------------------
       */

      if (
          (now - last_encoder_ms)
              >= ENCODER_SAMPLE_MS
      )
      {
          uint32_t dt =
              now - last_encoder_ms;

          last_encoder_ms = now;

          Encoder_Update(dt);
      }


      /*
       * -------------------------
       * Telemetry
       * -------------------------
       */

      if (
          (now - last_telemetry_ms)
              >= TELEMETRY_PERIOD_MS
      )
      {
          last_telemetry_ms = now;

          int len = snprintf(
              usb_buffer,
              sizeof(usb_buffer),

              "TEL %ld %d %ld %ld %d\r\n",

              (long)encoder_position,
              encoder_delta,
              (long)encoder_cps,
              (long)encoder_rpm_x10,
              motor_command
          );

          CDC_Transmit_FS(
              (uint8_t *)usb_buffer,
              (uint16_t)len
          );
      }
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 8399;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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
