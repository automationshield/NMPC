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
#include "i2c.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "arduino_wrapper.h"
#include "control_fnc.h"
#include "user_defines.h"
#include "furuta_acados.h"
#include "arm_reference.h"
#include "nmpc_qp_config.h"
#include "nmpc_swing_config.h"
#include "nmpc_weights.h"
#include "furuta_mhe.h"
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

COM_InitTypeDef BspCOMInit;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
volatile uint8_t next_step = 0;
volatile uint32_t next_step_count = 0;
volatile uint8_t control_overrun = 0;

volatile uint8_t user_button_pressed = 0;
volatile uint8_t experiment_started = 0;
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
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	/* USER CODE END SysInit */

	/* Initialize all configured peripherals */
	MX_GPIO_Init();
	MX_I2C1_Init();
	MX_TIM1_Init();
	MX_TIM6_Init();
	if (!ArmReference_Init()) Error_Handler();
	/* USER CODE BEGIN 2 */
	/* USER CODE END 2 */

	/* Initialize leds */
	BSP_LED_Init(LED_GREEN);
	BSP_LED_Init(LED_BLUE);
	BSP_LED_Init(LED_RED);

	/* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
	BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

	/* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
	BspCOMInit.BaudRate = 921600;
	BspCOMInit.WordLength = COM_WORDLENGTH_8B;
	BspCOMInit.StopBits = COM_STOPBITS_1;
	BspCOMInit.Parity = COM_PARITY_NONE;
	BspCOMInit.HwFlowCtl = COM_HWCONTROL_NONE;
	if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE) {
		Error_Handler();
	}
    // Below the motor/20 ms timer priorities; transmit telemetry while computing.
    HAL_NVIC_SetPriority(USART3_IRQn,7,0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */

	Serial_println("Press USER button to start experiment...");
	while (!user_button_pressed)
	{
	    ArmReference_Update(0);
	    actuatorWrite(5000);
	    BSP_LED_Toggle(LED_GREEN);
	    HAL_Delay(100);

	    if (furutaInitData())
	    {
	        break;
	    }
	}

	delay(2000);
	user_button_pressed = 0;
	experiment_started = 1;
    ArmReference_Reset();

	BSP_LED_On(LED_GREEN);
	BSP_LED_Off(LED_RED);

	Furuta_Init();
	if (!Furuta_Calibrate()) {
		actuatorStop();
		Serial_println("Calibration failed - let pendulum hang freely, then reset board");
		while (1) {
			BSP_LED_Toggle(LED_RED);
			delay(200);
		}
	}

	Serial_println("Init done");
	Serial_printStr("State estimator: ");
#if DEF_STATE_ESTIMATOR == ESTIMATOR_EKF
	Serial_println("EKF (nominal model)");
#elif DEF_STATE_ESTIMATOR == ESTIMATOR_MHE
    Serial_println("MHE standalone (own arrival marginalization; FD fallback)");
#else
	Serial_println("finite differences");
#endif
    Serial_printStr("Estimator comparison enabled: ");
    Serial_println(DEF_ESTIMATOR_COMPARE);
    Serial_printStr("Diagnostic EKF alongside MHE (not used by MHE/control): ");
    Serial_println(DEF_MHE_COMPARE_EKF);
    Serial_printStr("Arm reference source: ");
#if DEF_ARM_REFERENCE_SEQUENCE
#if DEF_ARM_REFERENCE_PATTERN == 1
    Serial_printStr("BIPOLAR_STEP sequence [+pi/2,-pi/2] rad; 5 s/value; 10 s/cycle; starts after 2 s stabilization; no slew\r\n");
#else
    Serial_printStr("EMPC repeating sequence [0.8,1,-0.55,1,0.35,-0.35,-0.8,1,0] rad; 6 s/value; 54 s/cycle; starts after 2 s stabilization; no slew\r\n");
#endif
#else
    Serial_printStr(DEF_ARM_REFERENCE_FROM_POT ? "potentiometer\r\n" : "constant\r\n");
#endif
    Serial_println("Model replay rows: interrupt UART, double buffer");
    Serial_printStr("NMPC QP profile: "); Serial_printStr(NMPC_QP_NAME);
    Serial_printStr(" / cond_N: ");
    Serial_printInt(NMPC_QP_PARTIAL ? DEF_NMPC_QP_COND_N : 0);
    Serial_printStr(" / max_iter: "); Serial_printInt(DEF_NMPC_QP_ITER_MAX);
    Serial_printStr(" / hessian: ");
    Serial_printStr(DEF_NMPC_EXACT_HESSIAN ? "exact" : "gauss_newton");
    Serial_printStr(" / RK4_substeps: "); Serial_printInt(DEF_NMPC_INTEGRATION_STEPS);
#if DEF_NMPC_QP_PROFILE == 5
    Serial_printStr(" / dual_factorization: forward / stage_solver: qpOASES");
#endif
#if DEF_NMPC_SWING_TUNED == 3
    Serial_printStr(" / swing: arm1_seed10_hyst_v3");
#elif DEF_NMPC_SWING_TUNED == 2
    Serial_printStr(" / swing: arm10_seed10_hyst_v2");
#elif DEF_NMPC_SWING_TUNED == 1
    Serial_printStr(" / swing: arm15_seed10_hyst");
#endif
    Serial_printStr("\r\n");
#if DEF_EKF_ENABLED
	Serial_printStr("EKF sigmas (arm_accel pend_accel arm_angle pend_angle): ");
	Serial_printFloat(DEF_EKF_ARM_ACCEL_SIGMA, 4);
	Serial_print(" "); Serial_printFloat(DEF_EKF_PEND_ACCEL_SIGMA, 4);
	Serial_print(" "); Serial_printFloat(DEF_EKF_ARM_MEAS_SIGMA_RAD, 4);
	Serial_print(" "); Serial_printFloat(DEF_EKF_PEND_MEAS_SIGMA_RAD, 4);
	Serial_printStr("\r\n");
#endif
	Serial_printStr("Arm reference [rad] = ");
	Serial_printFloat(DEF_ARM_REFERENCE_RAD, 3);
	Serial_printStr("\r\n");




#if DEF_MHE_ENABLED
    Serial_printStr("MHE create status / horizon: ");
    Serial_print(FurutaMHE_Init()); Serial_print(" / ");
    Serial_println(FurutaMHE_GetHorizon());
#endif
	FurutaState x0 = stateEstimate(DEF_TREG);
	Serial_printStr("NMPC stabilization arm position weight = ");
	Serial_printDouble(NMPC_W_STABILIZATION[0], 3);
	Serial_printStr("\r\n");
	Serial_printStr("NMPC stabilization reg_epsilon = ");
	Serial_printFloat(DEF_NMPC_STAB_REG_EPSILON, 6);
	Serial_printStr("\r\n");

	FurutaAcados_Create();
    Serial_printStr("ACADOS actual prediction horizon: ");
    Serial_printInt(FurutaAcados_GetHorizon()); Serial_printStr("\r\n");
	FurutaAcados_Initialize(x0);
	FurutaAcados_Preparation(x0);
	Serial_print("ACADOS created = ");
	Serial_print((int)FurutaAcados_IsCreated());
	Serial_print(" initialized = ");
	Serial_print((int)FurutaAcados_IsInitialized());
	Serial_print(" status = ");
	Serial_println(FurutaAcados_GetLastStatus());

	if (!FurutaAcados_IsCreated() || !FurutaAcados_IsInitialized()) {
		actuatorStop();
		while (1) {
			BSP_LED_Toggle(LED_RED);
			delay(200);
		}
	}
	next_step = 0;
	next_step_count = 0;
	control_overrun = 0;
#if _PRINTOUT == _PRINT_DIAGNOSTICS
	Serial_printStr("# arm_ref theta0 dtheta0 theta1 dtheta1 u feedback_status preparation_status mode sensor_us feedback_us preparation_us prev_step_us max_step_us dt_us pot_adc pot_valid arm_target\r\n");
#elif _PRINTOUT == _PRINT_MODEL_REPLAY
    Serial_printStr("# sample dt_us raw_theta0 fd_dtheta0 raw_theta1 fd_dtheta1 u arm_ref actuation_delay_us feedback_status preparation_status prev_step_us motor_speed_cmd pulse_speed ekf_theta0 ekf_dtheta0 ekf_theta1 ekf_dtheta1 ekf_us mhe_theta0 mhe_dtheta0 mhe_theta1 mhe_dtheta1 mhe_status mhe_us mhe_max_us serial_dropped\r\n");
#endif
	uint32_t last_control_step_us = 0;
	HAL_TIM_Base_Start_IT(&htim6);

	while (1) {

		if (control_overrun) {
			actuatorStop();

			Serial_println("CONTROL OVERRUN - experiment stopped");
			Serial_printStr("Last control step [us]: ");
			Serial_printUInt(last_control_step_us);
			Serial_printStr("\r\n");
            Serial_printStr("Last serial output [us]: ");
            Serial_printUInt(Control_GetLastPrintTimeUs()); Serial_printStr("\r\n");
            Serial_printStr("Last MHE [us]: ");
            Serial_printUInt(Furuta_GetMHETimeUs()); Serial_printStr("\r\n");

			while (1) {
				BSP_LED_Toggle(LED_RED);
				BSP_LED_Toggle(LED_GREEN);
				delay(200);
			}
		}

		if (next_step) {

			uint32_t t0 = DWT->CYCCNT;

			step();

			uint32_t t1 = DWT->CYCCNT;
			uint32_t cycles = t1 - t0;


			 //CPU clock máš 480 MHz:
			 //time_us = cycles / 480

			last_control_step_us = cycles / (SystemCoreClock / 1000000U);

			//Serial_print("step_us = ");
			//Serial_print(time_us);
			//Serial_print(" ");

			next_step = 0;
			/*actuatorWrite(3.14);
			 FurutaState x = stateEstimate(0.01f);
			 Serial_print(0);
			 Serial_print(" ");
			 Serial_print(x.theta0);

			 Serial_print(" ");
			 Serial_print(x.theta0_dot);

			 Serial_print(" ");
			 Serial_print(x.theta1);

			 Serial_print(" ");
			 Serial_print(x.theta1_dot);

			 Serial_print(" ");
			 Serial_println(3.14);*/

			//BSP_LED_Toggle(LED_RED);

		}

		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */
	}
	/* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
	RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

	/** Supply configuration update enable
	 */
	HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

	/** Configure the main internal regulator output voltage
	 */
	__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

	while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {
	}

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
	RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
	RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
	RCC_OscInitStruct.PLL.PLLM = 4;
	RCC_OscInitStruct.PLL.PLLN = 60;
	RCC_OscInitStruct.PLL.PLLP = 2;
	RCC_OscInitStruct.PLL.PLLQ = 4;
	RCC_OscInitStruct.PLL.PLLR = 2;
	RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
	RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
	RCC_OscInitStruct.PLL.PLLFRACN = 0;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_D3PCLK1
			| RCC_CLOCKTYPE_D1PCLK1;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
	RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
	RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
		Error_Handler();
	}
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	Furuta_OnTimerElapsed(htim);

	/*
	 * TIM6 = riadiaca perióda 10 ms
	 */
	if (htim->Instance == TIM6) {
		next_step_count++;

		if (next_step == 1) {
			control_overrun = 1;
		}

		next_step = 1;

	}
}

void BSP_PB_Callback(Button_TypeDef Button) {
	if (Button == BUTTON_USER) {
		user_button_pressed = 1;
	}
}
/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
	/* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
