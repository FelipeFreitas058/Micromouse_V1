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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>

#include "maze_solver.h"
#include "bsp_motor.h"
#include "bsp_encoder.h"
#include "bsp_ir_sensor.h"
#include "bsp_led.h"
#include "bsp_bluetooth.h"
#include "bsp_input.h"
#include "odometry.h"
#include "motion_control.h"
#include "bsp_imu.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
	MOTOR_FOWARD, MOTOR_BACKWARD, MOTOR_BREAK, MOTOR_STOP
} Motor_State_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PWM_PERIOD_STEPS 4800

/* Evita condição de corrida entre o loop principal e Motion_Update1kHz() na ISR do TIM1 */
#define CALL_MOTION_SAFE(expr) do { \
	__disable_irq();                \
	(expr);                         \
	__enable_irq();                 \
} while (0)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static float lin_kp = 20.0f, lin_ki = 0.0f, lin_kd = 0.9f, lin_kff = 1.2f;
static float ang_kp = 20.0f, ang_ki = 5.0f, ang_kd = 0.0f, ang_kff = 0.4f;
static float wall_kp = 1.2f, wall_ki = 0.0f, wall_kd = 0.1f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */
static void Process_BT_Commands(void);
static void Parse_Command(char *cmd_str);
static bool Parse_FloatArg(const char *str, float *out_val);
static bool Parse_Uint8Arg(const char *str, uint8_t *out_val);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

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
	MX_DMA_Init();
	MX_ADC1_Init();
	MX_TIM2_Init();
	MX_TIM5_Init();
	MX_TIM3_Init();
	MX_TIM1_Init();
	MX_TIM4_Init();
	MX_USART2_UART_Init();
	MX_I2C2_Init();
	/* USER CODE BEGIN 2 */
	BSP_Input_Init();
	BSP_LED_Init();
	BSP_BT_Init();
	BSP_Motor_Init();
	BSP_Encoder_Init();
	BSP_IR_Init();

	BSP_Motor_Coast(MOTOR_LEFT);
	BSP_Motor_Coast(MOTOR_RIGHT);

	BSP_LED_SetPattern(COLOR_RED, LED_MODE_BREATHE, 500);
	HAL_Delay(1500);
	if (!BSP_IMU_Init(&hi2c2)) {
		while (1) {
			HAL_Delay(100);
		}
	}
	BSP_IMU_CalibrateGyroZ(1000);

	Odom_Init();
	Odom_Reset();
	Motion_Init();
	Motion_SetLinearTunings(lin_kp, lin_ki, lin_kd, lin_kff);
	Motion_SetAngularTunings(ang_kp, ang_ki, ang_kd, ang_kff);
	Motion_SetWallTunings(wall_kp, wall_ki, wall_kd);

	MazeSolver_Init(WALL_FOLLOW_RIGHT);

	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 18); /* LED IR fica aceso por 18 us */
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 8); /* ADC amostra aos 8 us (termina em ~14.7 us) */
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 18);

	BSP_LED_SetPattern(COLOR_BLUE, LED_MODE_BREATHE, 1500);

	HAL_GPIO_WritePin(M_DRIVER_SLEEP_GPIO_Port, M_DRIVER_SLEEP_Pin,
			GPIO_PIN_SET);

	BSP_BT_Printf("Micromouse V1 Iniciado!\r\n");

	uint32_t last_bt_tx_ms = 0;
	bool flag = false;
	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1) {
		uint32_t now = HAL_GetTick();

		if ((now - last_bt_tx_ms) >= 200) {
			last_bt_tx_ms = now;

			/* Envia os dados de forma não bloqueante (enfileira no buffer TX) */
			BSP_BT_Printf(
					"Distancia: %.1f, Angulo: %.1f, Vel_E: %.1f, Vel_D: %.1f, FL: %.1f, SL: %.1f, FR: %.1f, SR: %.1f, \r\n",
					Odom_GetTotalDistanceMM(), Odom_GetHeadingDeg(),
					BSP_Encoder_GetVelocityMMS(MOTOR_LEFT),
					BSP_Encoder_GetVelocityMMS(MOTOR_RIGHT),
					BSP_IR_GetDistanceMM(IR_FRONT_LEFT),
					BSP_IR_GetDistanceMM(IR_LEFT_45),
					BSP_IR_GetDistanceMM(IR_FRONT_RIGHT),
					BSP_IR_GetDistanceMM(IR_RIGHT_45));
		}

		if (BSP_Button_IsPressed()) {
			flag = !flag;
			if (flag == true) {
				HAL_Delay(3000);
				MazeSolver_Start(MAZE_START_X, MAZE_START_Y, MAZE_START_DIR, MAZE_GOAL_X, MAZE_GOAL_Y);
				BSP_LED_SetPattern(COLOR_YELLOW, LED_MODE_BREATHE, 750);
			} else {
				CALL_MOTION_SAFE(Motion_StopAndCoast());
				MazeSolver_Stop();
				BSP_LED_SetPattern(COLOR_BLUE, LED_MODE_BREATHE, 1500);
				HAL_Delay(500);
			}
		}

		MazeSolver_Tick();
		Process_BT_Commands();
		BSP_LED_Tick(HAL_GetTick());
	}
	/* USER CODE END WHILE */

	/* USER CODE BEGIN 3 */
}
/* USER CODE END 3 */

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
	RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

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
	RCC_OscInitStruct.PLL.PLLM = 25;
	RCC_OscInitStruct.PLL.PLLN = 192;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
	RCC_OscInitStruct.PLL.PLLQ = 4;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) {
		Error_Handler();
	}
}

/**
 * @brief ADC1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_ADC1_Init(void) {

	/* USER CODE BEGIN ADC1_Init 0 */

	/* USER CODE END ADC1_Init 0 */

	ADC_ChannelConfTypeDef sConfig = { 0 };
	ADC_InjectionConfTypeDef sConfigInjected = { 0 };

	/* USER CODE BEGIN ADC1_Init 1 */

	/* USER CODE END ADC1_Init 1 */

	/** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
	 */
	hadc1.Instance = ADC1;
	hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
	hadc1.Init.Resolution = ADC_RESOLUTION_12B;
	hadc1.Init.ScanConvMode = ENABLE;
	hadc1.Init.ContinuousConvMode = DISABLE;
	hadc1.Init.DiscontinuousConvMode = DISABLE;
	hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
	hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T1_CC2;
	hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
	hadc1.Init.NbrOfConversion = 4;
	hadc1.Init.DMAContinuousRequests = ENABLE;
	hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
	if (HAL_ADC_Init(&hadc1) != HAL_OK) {
		Error_Handler();
	}

	/** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
	 */
	sConfig.Channel = ADC_CHANNEL_4;
	sConfig.Rank = 1;
	sConfig.SamplingTime = ADC_SAMPLETIME_28CYCLES;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
		Error_Handler();
	}

	/** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
	 */
	sConfig.Channel = ADC_CHANNEL_5;
	sConfig.Rank = 2;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
		Error_Handler();
	}

	/** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
	 */
	sConfig.Channel = ADC_CHANNEL_6;
	sConfig.Rank = 3;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
		Error_Handler();
	}

	/** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
	 */
	sConfig.Channel = ADC_CHANNEL_7;
	sConfig.Rank = 4;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
		Error_Handler();
	}

	/** Configures for the selected ADC injected channel its corresponding rank in the sequencer and its sample time
	 */
	sConfigInjected.InjectedChannel = ADC_CHANNEL_4;
	sConfigInjected.InjectedRank = 1;
	sConfigInjected.InjectedNbrOfConversion = 4;
	sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_28CYCLES;
	sConfigInjected.ExternalTrigInjecConvEdge =
	ADC_EXTERNALTRIGINJECCONVEDGE_RISING;
	sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJECCONV_T1_CC4;
	sConfigInjected.AutoInjectedConv = DISABLE;
	sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
	sConfigInjected.InjectedOffset = 0;
	if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK) {
		Error_Handler();
	}

	/** Configures for the selected ADC injected channel its corresponding rank in the sequencer and its sample time
	 */
	sConfigInjected.InjectedChannel = ADC_CHANNEL_5;
	sConfigInjected.InjectedRank = 2;
	if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK) {
		Error_Handler();
	}

	/** Configures for the selected ADC injected channel its corresponding rank in the sequencer and its sample time
	 */
	sConfigInjected.InjectedChannel = ADC_CHANNEL_6;
	sConfigInjected.InjectedRank = 3;
	if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK) {
		Error_Handler();
	}

	/** Configures for the selected ADC injected channel its corresponding rank in the sequencer and its sample time
	 */
	sConfigInjected.InjectedChannel = ADC_CHANNEL_7;
	sConfigInjected.InjectedRank = 4;
	if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN ADC1_Init 2 */

	/* USER CODE END ADC1_Init 2 */

}

/**
 * @brief I2C2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C2_Init(void) {

	/* USER CODE BEGIN I2C2_Init 0 */

	/* USER CODE END I2C2_Init 0 */

	/* USER CODE BEGIN I2C2_Init 1 */

	/* USER CODE END I2C2_Init 1 */
	hi2c2.Instance = I2C2;
	hi2c2.Init.ClockSpeed = 400000;
	hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
	hi2c2.Init.OwnAddress1 = 0;
	hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c2.Init.OwnAddress2 = 0;
	hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c2) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN I2C2_Init 2 */

	/* USER CODE END I2C2_Init 2 */

}

/**
 * @brief TIM1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM1_Init(void) {

	/* USER CODE BEGIN TIM1_Init 0 */

	/* USER CODE END TIM1_Init 0 */

	TIM_ClockConfigTypeDef sClockSourceConfig = { 0 };
	TIM_MasterConfigTypeDef sMasterConfig = { 0 };
	TIM_OC_InitTypeDef sConfigOC = { 0 };
	TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = { 0 };

	/* USER CODE BEGIN TIM1_Init 1 */

	/* USER CODE END TIM1_Init 1 */
	htim1.Instance = TIM1;
	htim1.Init.Prescaler = 95;
	htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim1.Init.Period = 1000 - 1;
	htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim1.Init.RepetitionCounter = 0;
	htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim1) != HAL_OK) {
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_TIM_OC_Init(&htim1) != HAL_OK) {
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig)
			!= HAL_OK) {
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = 50;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
	sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
	sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
	if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1)
			!= HAL_OK) {
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_PWM2;
	sConfigOC.Pulse = 40;
	if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2)
			!= HAL_OK) {
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_TIMING;
	sConfigOC.Pulse = 50;
	if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) {
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_PWM2;
	sConfigOC.Pulse = 950;
	if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4)
			!= HAL_OK) {
		Error_Handler();
	}
	sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
	sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
	sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
	sBreakDeadTimeConfig.DeadTime = 0;
	sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
	sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
	sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
	if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig)
			!= HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN TIM1_Init 2 */

	/* USER CODE END TIM1_Init 2 */
	HAL_TIM_MspPostInit(&htim1);

}

/**
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void) {

	/* USER CODE BEGIN TIM2_Init 0 */

	/* USER CODE END TIM2_Init 0 */

	TIM_Encoder_InitTypeDef sConfig = { 0 };
	TIM_MasterConfigTypeDef sMasterConfig = { 0 };

	/* USER CODE BEGIN TIM2_Init 1 */

	/* USER CODE END TIM2_Init 1 */
	htim2.Instance = TIM2;
	htim2.Init.Prescaler = 0;
	htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim2.Init.Period = 4294967295;
	htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
	sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
	sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
	sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
	sConfig.IC1Filter = 0;
	sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
	sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
	sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
	sConfig.IC2Filter = 0;
	if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK) {
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig)
			!= HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN TIM2_Init 2 */

	/* USER CODE END TIM2_Init 2 */

}

/**
 * @brief TIM3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM3_Init(void) {

	/* USER CODE BEGIN TIM3_Init 0 */

	/* USER CODE END TIM3_Init 0 */

	TIM_MasterConfigTypeDef sMasterConfig = { 0 };
	TIM_OC_InitTypeDef sConfigOC = { 0 };

	/* USER CODE BEGIN TIM3_Init 1 */

	/* USER CODE END TIM3_Init 1 */
	htim3.Instance = TIM3;
	htim3.Init.Prescaler = 0;
	htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim3.Init.Period = 4800 - 1;
	htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) {
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig)
			!= HAL_OK) {
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = 0;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
	if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4)
			!= HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN TIM3_Init 2 */

	/* USER CODE END TIM3_Init 2 */
	HAL_TIM_MspPostInit(&htim3);

}

/**
 * @brief TIM4 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM4_Init(void) {

	/* USER CODE BEGIN TIM4_Init 0 */

	/* USER CODE END TIM4_Init 0 */

	TIM_MasterConfigTypeDef sMasterConfig = { 0 };
	TIM_OC_InitTypeDef sConfigOC = { 0 };

	/* USER CODE BEGIN TIM4_Init 1 */

	/* USER CODE END TIM4_Init 1 */
	htim4.Instance = TIM4;
	htim4.Init.Prescaler = 96 - 1;
	htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim4.Init.Period = 200 - 1;
	htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	if (HAL_TIM_PWM_Init(&htim4) != HAL_OK) {
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig)
			!= HAL_OK) {
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = 0;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
	if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3)
			!= HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN TIM4_Init 2 */

	/* USER CODE END TIM4_Init 2 */
	HAL_TIM_MspPostInit(&htim4);

}

/**
 * @brief TIM5 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM5_Init(void) {

	/* USER CODE BEGIN TIM5_Init 0 */

	/* USER CODE END TIM5_Init 0 */

	TIM_Encoder_InitTypeDef sConfig = { 0 };
	TIM_MasterConfigTypeDef sMasterConfig = { 0 };

	/* USER CODE BEGIN TIM5_Init 1 */

	/* USER CODE END TIM5_Init 1 */
	htim5.Instance = TIM5;
	htim5.Init.Prescaler = 0;
	htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim5.Init.Period = 4294967295;
	htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
	sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
	sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
	sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
	sConfig.IC1Filter = 0;
	sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
	sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
	sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
	sConfig.IC2Filter = 0;
	if (HAL_TIM_Encoder_Init(&htim5, &sConfig) != HAL_OK) {
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig)
			!= HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN TIM5_Init 2 */

	/* USER CODE END TIM5_Init 2 */

}

/**
 * @brief USART2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART2_UART_Init(void) {

	/* USER CODE BEGIN USART2_Init 0 */

	/* USER CODE END USART2_Init 0 */

	/* USER CODE BEGIN USART2_Init 1 */

	/* USER CODE END USART2_Init 1 */
	huart2.Instance = USART2;
	huart2.Init.BaudRate = 115200;
	huart2.Init.WordLength = UART_WORDLENGTH_8B;
	huart2.Init.StopBits = UART_STOPBITS_1;
	huart2.Init.Parity = UART_PARITY_NONE;
	huart2.Init.Mode = UART_MODE_TX_RX;
	huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart2.Init.OverSampling = UART_OVERSAMPLING_16;
	if (HAL_UART_Init(&huart2) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USART2_Init 2 */

	/* USER CODE END USART2_Init 2 */

}

/**
 * Enable DMA controller clock
 */
static void MX_DMA_Init(void) {

	/* DMA controller clock enable */
	__HAL_RCC_DMA2_CLK_ENABLE();

	/* DMA interrupt init */
	/* DMA2_Stream0_IRQn interrupt configuration */
	HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
	GPIO_InitTypeDef GPIO_InitStruct = { 0 };
	/* USER CODE BEGIN MX_GPIO_Init_1 */

	/* USER CODE END MX_GPIO_Init_1 */

	/* GPIO Ports Clock Enable */
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOH_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(M_DRIVER_SLEEP_GPIO_Port, M_DRIVER_SLEEP_Pin,
			GPIO_PIN_RESET);

	/*Configure GPIO pin : M_DRIVER_SLEEP_Pin */
	GPIO_InitStruct.Pin = M_DRIVER_SLEEP_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(M_DRIVER_SLEEP_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pins : SW1_Pin SW2_Pin SW3_Pin SW4_Pin */
	GPIO_InitStruct.Pin = SW1_Pin | SW2_Pin | SW3_Pin | SW4_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLUP;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	/*Configure GPIO pin : KEY_Pin */
	GPIO_InitStruct.Pin = KEY_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLUP;
	HAL_GPIO_Init(KEY_GPIO_Port, &GPIO_InitStruct);

	/* USER CODE BEGIN MX_GPIO_Init_2 */

	/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
	if (hi2c->Instance == I2C2) {
		BSP_IMU_OnI2CCompleteISR();
	}
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
	if (hi2c->Instance == I2C2) {
		BSP_IMU_OnI2CErrorISR();
	}
}

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim) {
	if (htim->Instance == TIM1 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) {
		BSP_IR_UpdateFromISR(); /* 1. Subtrai ambiente e calcula distâncias IR */
		BSP_Encoder_Update(0.001f); /* 2. Lê encoders (TIM2 e TIM5) */
		Odom_Update(); /* 3. Calcula posição (X, Y) e ângulo */
		Motion_Update1kHz(0.001f);
	}
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart->Instance == USART2) {
		BSP_BT_OnTxCompleteISR();
	}
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart->Instance == USART2) {
		BSP_BT_OnRxCompleteISR();
	}
}

static bool Parse_FloatArg(const char *str, float *out_val) {
	if (str == NULL) {
		return false;
	}
	char *endptr = NULL;
	float val = strtof(str, &endptr);
	if (endptr == str || *endptr != '\0') {
		return false;
	}
	*out_val = val;
	return true;
}

static bool Parse_Uint8Arg(const char *str, uint8_t *out_val) {
	if (str == NULL) {
		return false;
	}
	char *endptr = NULL;
	unsigned long val = strtoul(str, &endptr, 10);
	if (endptr == str || *endptr != '\0' || val > 255UL) {
		return false;
	}
	*out_val = (uint8_t) val;
	return true;
}

static bool Parse_Int8Arg(const char *str, int8_t *out_val) {
	if (str == NULL) {
		return false;
	}
	char *endptr = NULL;
	long val = strtol(str, &endptr, 10);
	if (endptr == str || *endptr != '\0' || val < -127L || val > 127L) {
		return false;
	}
	*out_val = (int8_t) val;
	return true;
}

static void Parse_Command(char *cmd_str) {
	char *cmd = strtok(cmd_str, " ");
	if (cmd == NULL) {
		return;
	}

	/* ==================== COMANDOS DE MOVIMENTO ==================== */
	if (strcmp(cmd, "stop") == 0) {
		CALL_MOTION_SAFE(Motion_StopAndCoast());
		BSP_BT_Printf("OK -> StopAndCoast\r\n");

	} else if (strcmp(cmd, "hold") == 0) {
		CALL_MOTION_SAFE(Motion_HoldPosition());
		BSP_BT_Printf("OK -> HoldPosition\r\n");

	} else if (strcmp(cmd, "alinha") == 0) {
		CALL_MOTION_SAFE(Motion_AlignFrontWall());
		BSP_BT_Printf("OK -> AlignFrontWall\r\n");

	} else if (strcmp(cmd, "reset") == 0) {
		CALL_MOTION_SAFE(Odom_Reset());
		BSP_BT_Printf("OK -> Odom_Reset\r\n");

	} else if (strcmp(cmd, "gira") == 0) {
		char *arg1 = strtok(NULL, " ");
		char *arg2 = strtok(NULL, " ");
		float angle_deg = 90.0f;
		float omega_degs = 180.0f;

		if (arg1 != NULL && !Parse_FloatArg(arg1, &angle_deg)) {
			BSP_BT_Printf("Erro: angulo invalido '%s'\r\n", arg1);
			return;
		}
		if (arg2 != NULL && !Parse_FloatArg(arg2, &omega_degs)) {
			BSP_BT_Printf("Erro: vel angular invalida '%s'\r\n", arg2);
			return;
		}

		CALL_MOTION_SAFE(Motion_TurnInPlace(angle_deg, omega_degs));
		BSP_BT_Printf("OK -> TurnInPlace(%.1f deg, %.1f deg/s)\r\n", angle_deg,
				omega_degs);

	} else if (strcmp(cmd, "reta") == 0) {
		char *arg1 = strtok(NULL, " ");
		char *arg2 = strtok(NULL, " ");
		char *arg3 = strtok(NULL, " ");
		float dist_mm = 0.0f;
		float v_cruise = 200.0f;
		float v_end = 0.0f;

		if (!Parse_FloatArg(arg1, &dist_mm)) {
			BSP_BT_Printf("Uso: reta <dist_mm> [v_cruise] [v_end]\r\n");
			return;
		}
		if (arg2 != NULL && !Parse_FloatArg(arg2, &v_cruise)) {
			BSP_BT_Printf("Erro: v_cruise invalida '%s'\r\n", arg2);
			return;
		}
		if (arg3 != NULL && !Parse_FloatArg(arg3, &v_end)) {
			BSP_BT_Printf("Erro: v_end invalida '%s'\r\n", arg3);
			return;
		}

		CALL_MOTION_SAFE(Motion_MoveStraight(dist_mm, v_cruise, v_end));
		BSP_BT_Printf("OK -> MoveStraight(%.1f mm, %.1f, %.1f)\r\n", dist_mm,
				v_cruise, v_end);

	} else if (strcmp(cmd, "cel") == 0) {
		char *arg1 = strtok(NULL, " ");
		char *arg2 = strtok(NULL, " ");
		char *arg3 = strtok(NULL, " ");
		int8_t num_cells = 0;
		float v_cruise = 200.0f;
		uint8_t stop_flag = 1;

		if (!Parse_Int8Arg(arg1, &num_cells) || num_cells == 0) {
			BSP_BT_Printf(
					"Uso: cel <num_celulas_+- > [v_cruise] [stop_0_ou_1]\r\n");
			return;
		}
		if (arg2 != NULL && !Parse_FloatArg(arg2, &v_cruise)) {
			BSP_BT_Printf("Erro: v_cruise invalida '%s'\r\n", arg2);
			return;
		}
		if (arg3 != NULL && !Parse_Uint8Arg(arg3, &stop_flag)) {
			BSP_BT_Printf("Erro: stop invalido '%s' (use 0 ou 1)\r\n", arg3);
			return;
		}

		bool stop_at_end = (stop_flag != 0);
		CALL_MOTION_SAFE(Motion_MoveCells(num_cells, v_cruise, stop_at_end));
		BSP_BT_Printf("OK -> MoveCells(%d, %.1f mm/s, stop=%u)\r\n",
				(int) num_cells, v_cruise, stop_at_end ? 1U : 0U);

		/* ==================== PID EM BLOCO POR CONTROLADOR ==================== */
	} else if (strcmp(cmd, "pid_lin") == 0) {
		float kp, ki, kd, kff = lin_kff;
		char *a1 = strtok(NULL, " ");
		char *a2 = strtok(NULL, " ");
		char *a3 = strtok(NULL, " ");
		char *a4 = strtok(NULL, " ");

		if (!Parse_FloatArg(a1, &kp) || !Parse_FloatArg(a2, &ki)
				|| !Parse_FloatArg(a3, &kd)
				|| (a4 != NULL && !Parse_FloatArg(a4, &kff))) {
			BSP_BT_Printf("Uso: pid_lin <kp> <ki> <kd> [kff]\r\n");
			return;
		}
		lin_kp = kp;
		lin_ki = ki;
		lin_kd = kd;
		lin_kff = kff;
		CALL_MOTION_SAFE(
				Motion_SetLinearTunings(lin_kp, lin_ki, lin_kd, lin_kff));
		BSP_BT_Printf("OK -> LIN: kp=%.4f ki=%.4f kd=%.4f kff=%.4f\r\n", lin_kp,
				lin_ki, lin_kd, lin_kff);

	} else if (strcmp(cmd, "pid_ang") == 0) {
		float kp, ki, kd, kff = ang_kff;
		char *a1 = strtok(NULL, " ");
		char *a2 = strtok(NULL, " ");
		char *a3 = strtok(NULL, " ");
		char *a4 = strtok(NULL, " ");

		if (!Parse_FloatArg(a1, &kp) || !Parse_FloatArg(a2, &ki)
				|| !Parse_FloatArg(a3, &kd)
				|| (a4 != NULL && !Parse_FloatArg(a4, &kff))) {
			BSP_BT_Printf("Uso: pid_ang <kp> <ki> <kd> [kff]\r\n");
			return;
		}
		ang_kp = kp;
		ang_ki = ki;
		ang_kd = kd;
		ang_kff = kff;
		CALL_MOTION_SAFE(
				Motion_SetAngularTunings(ang_kp, ang_ki, ang_kd, ang_kff));
		BSP_BT_Printf("OK -> ANG: kp=%.4f ki=%.4f kd=%.4f kff=%.4f\r\n", ang_kp,
				ang_ki, ang_kd, ang_kff);

	} else if (strcmp(cmd, "pid_wall") == 0) {
		float kp, ki, kd;
		char *a1 = strtok(NULL, " ");
		char *a2 = strtok(NULL, " ");
		char *a3 = strtok(NULL, " ");

		if (!Parse_FloatArg(a1, &kp) || !Parse_FloatArg(a2, &ki)
				|| !Parse_FloatArg(a3, &kd)) {
			BSP_BT_Printf("Uso: pid_wall <kp> <ki> <kd>\r\n");
			return;
		}
		wall_kp = kp;
		wall_ki = ki;
		wall_kd = kd;
		CALL_MOTION_SAFE(Motion_SetWallTunings(wall_kp, wall_ki, wall_kd));
		BSP_BT_Printf("OK -> WALL: kp=%.4f ki=%.4f kd=%.4f\r\n", wall_kp,
				wall_ki, wall_kd);

		/* ==================== GANHOS PID INDIVIDUAIS ==================== */
	} else if (strcmp(cmd, "kp_lin") == 0 || strcmp(cmd, "ki_lin") == 0
			|| strcmp(cmd, "kd_lin") == 0 || strcmp(cmd, "kff_lin") == 0) {
		float val;
		if (!Parse_FloatArg(strtok(NULL, " "), &val)) {
			BSP_BT_Printf("Uso: %s <valor>\r\n", cmd);
			return;
		}
		if (strcmp(cmd, "kp_lin") == 0)
			lin_kp = val;
		else if (strcmp(cmd, "ki_lin") == 0)
			lin_ki = val;
		else if (strcmp(cmd, "kd_lin") == 0)
			lin_kd = val;
		else
			lin_kff = val;

		CALL_MOTION_SAFE(
				Motion_SetLinearTunings(lin_kp, lin_ki, lin_kd, lin_kff));
		BSP_BT_Printf("OK -> LIN: kp=%.4f ki=%.4f kd=%.4f kff=%.4f\r\n", lin_kp,
				lin_ki, lin_kd, lin_kff);

	} else if (strcmp(cmd, "kp_ang") == 0 || strcmp(cmd, "ki_ang") == 0
			|| strcmp(cmd, "kd_ang") == 0 || strcmp(cmd, "kff_ang") == 0) {
		float val;
		if (!Parse_FloatArg(strtok(NULL, " "), &val)) {
			BSP_BT_Printf("Uso: %s <valor>\r\n", cmd);
			return;
		}
		if (strcmp(cmd, "kp_ang") == 0)
			ang_kp = val;
		else if (strcmp(cmd, "ki_ang") == 0)
			ang_ki = val;
		else if (strcmp(cmd, "kd_ang") == 0)
			ang_kd = val;
		else
			ang_kff = val;

		CALL_MOTION_SAFE(
				Motion_SetAngularTunings(ang_kp, ang_ki, ang_kd, ang_kff));
		BSP_BT_Printf("OK -> ANG: kp=%.4f ki=%.4f kd=%.4f kff=%.4f\r\n", ang_kp,
				ang_ki, ang_kd, ang_kff);

	} else if (strcmp(cmd, "kp_wall") == 0 || strcmp(cmd, "ki_wall") == 0
			|| strcmp(cmd, "kd_wall") == 0) {
		float val;
		if (!Parse_FloatArg(strtok(NULL, " "), &val)) {
			BSP_BT_Printf("Uso: %s <valor>\r\n", cmd);
			return;
		}
		if (strcmp(cmd, "kp_wall") == 0)
			wall_kp = val;
		else if (strcmp(cmd, "ki_wall") == 0)
			wall_ki = val;
		else
			wall_kd = val;

		CALL_MOTION_SAFE(Motion_SetWallTunings(wall_kp, wall_ki, wall_kd));
		BSP_BT_Printf("OK -> WALL: kp=%.4f ki=%.4f kd=%.4f\r\n", wall_kp,
				wall_ki, wall_kd);

		/* ==================== CONSULTA DE GANHOS ==================== */
	} else if (strcmp(cmd, "get") == 0) {
		BSP_BT_Printf("LIN : kp=%.4f ki=%.4f kd=%.4f kff=%.4f\r\n", lin_kp,
				lin_ki, lin_kd, lin_kff);
		BSP_BT_Printf("ANG : kp=%.4f ki=%.4f kd=%.4f kff=%.4f\r\n", ang_kp,
				ang_ki, ang_kd, ang_kff);
		BSP_BT_Printf("WALL: kp=%.4f ki=%.4f kd=%.4f\r\n", wall_kp, wall_ki,
				wall_kd);

	} else {
		BSP_BT_Printf("Comando desconhecido: %s\r\n", cmd);
	}
}

static void Process_BT_Commands(void) {
	static char rx_line[64];
	static uint8_t rx_idx = 0;
	uint8_t byte;

	/* Drena todos os bytes que já chegaram na interrupção da UART */
	while (BSP_BT_ReadByte(&byte)) {
		if (byte == '\n' || byte == '\r') {
			if (rx_idx > 0) {
				rx_line[rx_idx] = '\0'; /* Finaliza a string em C */
				Parse_Command(rx_line); /* Interpreta o comando */
				rx_idx = 0; /* Zera o índice para o próximo comando */
			}
		} else {
			if (rx_idx < (sizeof(rx_line) - 1U)) {
				rx_line[rx_idx++] = (char) byte;
			} else {
				/* Proteção contra estouro de buffer se vier lixo sem quebra de linha */
				rx_idx = 0;
			}
		}
	}
}
/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
	/* USER CODE BEGIN Error_Handler_Debug */
	__disable_irq();
	while (1) {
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
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
