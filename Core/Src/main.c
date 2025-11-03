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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include "core_cm3.h"
#include "stm32f1xx_hal.h" 
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define N1 GPIO_PIN_1
#define N2 GPIO_PIN_2
#define N3 GPIO_PIN_3
#define N4 GPIO_PIN_4
#define N5 GPIO_PIN_5
#define N6 GPIO_PIN_6
#define PORT GPIOA
#define CALIBRATION_PAGE_ADDRESS 0x0800FC00
#define CAL_PAGE_ADDR CALIBRATION_PAGE_ADDRESS
#define DELAY_MAX 1000
#define DELAY_MIN 50
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
volatile uint32_t t_rising = 0, t_falling = 0;
volatile uint32_t pwm_width = 1500;
volatile uint8_t capture_state = 0;
volatile uint16_t pwm_min;
volatile uint16_t pwm_max;
volatile uint8_t calibrated = 0;
volatile uint8_t new_pwm_value_ready = 0;
volatile uint16_t delay_time = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
#ifdef __GNUC__
  #define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
  #define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif
PUTCHAR_PROTOTYPE
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}

	
static inline void DWT_Delay_Init(void)
{
    /* enable TRC */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    /* enable counter */
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_us(uint32_t us)
{
    uint32_t ticks = (SystemCoreClock / 1000000UL) * us;
    uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < ticks) { __NOP(); }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM2)
	{
		if (capture_state == 0)
		{
			t_rising = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
			capture_state = 1;
			 __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_FALLING);
		} else {
			t_falling = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
			if (t_falling >= t_rising) {
				pwm_width = t_falling - t_rising;
			} else {
				pwm_width = (htim->Instance->ARR - t_rising + t_falling);
			}
			new_pwm_value_ready = 1;
			//printf("PWM capture: %u us\r\n", pwm_width);
			capture_state = 0;
			__HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
		}
	}
}
uint8_t save_calibration_to_flash(void)
{
    uint32_t data_to_save = ((uint32_t)pwm_max << 16) | (uint32_t)pwm_min;
    HAL_StatusTypeDef status;
    uint32_t PageError = 0;

    HAL_FLASH_Unlock();

    FLASH_EraseInitTypeDef EraseInitStruct;
    EraseInitStruct.TypeErase   = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.PageAddress = CAL_PAGE_ADDR;
    EraseInitStruct.NbPages     = 1;

    status = HAL_FLASHEx_Erase(&EraseInitStruct, &PageError);
    if (status != HAL_OK)
    {
        HAL_FLASH_Lock();
        printf("Flash erase failed, PageError=%u, status=%d\r\n", PageError, (int)status);
        return 0;
    }

    /* Program as two half-words to be broadly compatible with F1 HAL */
    uint16_t low  = (uint16_t)(data_to_save & 0xFFFF);
    uint16_t high = (uint16_t)((data_to_save >> 16) & 0xFFFF);

    status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, CAL_PAGE_ADDR, (uint32_t)low);
    if (status != HAL_OK) {
        HAL_FLASH_Lock();
        printf("Flash program low failed: %d\r\n", (int)status);
        return 0;
    }

    status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, CAL_PAGE_ADDR + 2, (uint32_t)high);
    if (status != HAL_OK) {
        HAL_FLASH_Lock();
        printf("Flash program high failed: %d\r\n", (int)status);
        return 0;
    }

    HAL_FLASH_Lock();

    /* verify readback */
    uint32_t rb = *(__IO uint32_t *)CAL_PAGE_ADDR;
    printf("Saved flash: 0x%08lX (expect 0x%08lX)\r\n", rb, data_to_save);
    return (rb == data_to_save) ? 1 : 0;
}

uint8_t load_calibration_from_flash(void)
{
    uint32_t data_loaded = *(__IO uint32_t *)CAL_PAGE_ADDR;
    printf("Flash read at load: 0x%08lX\r\n", data_loaded);

    if (data_loaded == 0xFFFFFFFF)
    {
        printf("Flash empty (0xFFFFFFFF)\r\n");
        return 0;
    }

    pwm_min = (uint16_t)(data_loaded & 0x0000FFFF);
    pwm_max = (uint16_t)(data_loaded >> 16);

    printf("Loaded pwm_min=%u pwm_max=%u\r\n", pwm_min, pwm_max);

    if (pwm_min < 500 || pwm_min > 1500 || pwm_max < 1500 || pwm_max > 2500)
    {
        printf("Loaded values out of range -> reject\r\n");
        return 0;
    }

    calibrated = 1;
    return 1;
}
void commutate_step(uint8_t step, uint8_t direction, uint16_t dead_time_us)
{
	HAL_GPIO_WritePin(PORT, N1|N2|N3|N4|N5|N6, GPIO_PIN_RESET);
	if (dead_time_us) delay_us(dead_time_us);
	if (direction == 0) {
        switch (step) {
            case 1: HAL_GPIO_WritePin(PORT, N1, GPIO_PIN_SET); HAL_GPIO_WritePin(PORT, N4, GPIO_PIN_SET); break;
            case 2: HAL_GPIO_WritePin(PORT, N1, GPIO_PIN_SET); HAL_GPIO_WritePin(PORT, N6, GPIO_PIN_SET); break;
            case 3: HAL_GPIO_WritePin(PORT, N3, GPIO_PIN_SET); HAL_GPIO_WritePin(PORT, N6, GPIO_PIN_SET); break;
            case 4: HAL_GPIO_WritePin(PORT, N3, GPIO_PIN_SET); HAL_GPIO_WritePin(PORT, N2, GPIO_PIN_SET); break;
            case 5: HAL_GPIO_WritePin(PORT, N5, GPIO_PIN_SET); HAL_GPIO_WritePin(PORT, N2, GPIO_PIN_SET); break;
            case 6: HAL_GPIO_WritePin(PORT, N5, GPIO_PIN_SET); HAL_GPIO_WritePin(PORT, N4, GPIO_PIN_SET); break;
            default: break;
        }
    } else {
        switch (step) {
            case 1: HAL_GPIO_WritePin(PORT, N5, GPIO_PIN_SET); HAL_GPIO_WritePin(PORT, N4, GPIO_PIN_SET); break; // tuong duong reverse step6
            case 2: HAL_GPIO_WritePin(PORT, N5, GPIO_PIN_SET); HAL_GPIO_WritePin(PORT, N2, GPIO_PIN_SET); break; // rev step5
            case 3: HAL_GPIO_WritePin(PORT, N3, GPIO_PIN_SET); HAL_GPIO_WritePin(PORT, N2, GPIO_PIN_SET); break; // rev step4
            case 4: HAL_GPIO_WritePin(PORT, N3, GPIO_PIN_SET); HAL_GPIO_WritePin(PORT, N6, GPIO_PIN_SET); break; // rev step3
            case 5: HAL_GPIO_WritePin(PORT, N1, GPIO_PIN_SET); HAL_GPIO_WritePin(PORT, N6, GPIO_PIN_SET); break; // rev step2
            case 6: HAL_GPIO_WritePin(PORT, N1, GPIO_PIN_SET); HAL_GPIO_WritePin(PORT, N4, GPIO_PIN_SET); break; // rev step1
            default: break;
        }
    }
}
void wait_for_pwm_stable(void)
{
	uint16_t last = pwm_width;
	for (int i = 0; i < 100; i++)
	{
		HAL_Delay(10);
    if (abs((int)pwm_width - (int)last) > 25) i = 0; // n?u thay d?i l?n, reset b? d?m
    last = pwm_width;
	}
}
void beep_motor(uint16_t freq, uint16_t duration_ms)
{
    uint32_t period_us = 1000000 / freq / 2; // chu k? n?a s�ng
    uint32_t cycles = (duration_ms * 1000) / (2 * period_us);

    for (uint32_t i = 0; i < cycles; i++) {
        HAL_GPIO_WritePin(PORT, N1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(PORT, N4, GPIO_PIN_RESET);
        delay_us(period_us);
        HAL_GPIO_WritePin(PORT, N1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(PORT, N4, GPIO_PIN_SET);
        delay_us(period_us);
    }
    HAL_GPIO_WritePin(PORT, N1|N4, GPIO_PIN_RESET);
}
void beep_sequence_startup(void)
{
    beep_motor(2000, 150); HAL_Delay(100);
    beep_motor(2500, 150); HAL_Delay(100);
    beep_motor(3000, 150);
}

void beep_sequence_calibrate_start(void)
{
    beep_motor(1500, 200);
    HAL_Delay(150);
    beep_motor(1500, 200);
}

void beep_sequence_calibrate_done(void)
{
    beep_motor(2000, 400);
    HAL_Delay(100);
    beep_motor(2500, 400);
}
void beep_sequence_uncalibrated(void)
{
    beep_motor(1000, 300);
    HAL_Delay(100);
    beep_motor(1000, 300);
}
void esc_calibrate(void)
{
    printf("=== ESC CALIBRATION START ===\r\n");
    HAL_Delay(500);

    wait_for_pwm_stable();
    printf("Set throttle to MAX...\r\n");

    while (pwm_width < 1800) {
        HAL_Delay(10);
    }

    pwm_max = pwm_width;
    printf("Max captured: %u us\r\n", pwm_max);
    HAL_Delay(500);

    printf("Now set throttle to MIN...\r\n");
    while (pwm_width > 1100) {
        HAL_Delay(10);
    }

    pwm_min = pwm_width;
    printf("Min captured: %u us\r\n", pwm_min);

    calibrated = 1;
    save_calibration_to_flash();

    printf("Calibration done!\r\n");
    printf("pwm_min = %u | pwm_max = %u\r\n", pwm_min, pwm_max);
    HAL_Delay(1000);
		new_pwm_value_ready = 0;
    HAL_Delay(100);  // Đợi callback capture PWM mới
    new_pwm_value_ready = 1;  // Force update delay_time lần đầu
    printf("=== ESC CALIBRATION COMPLETE ===\r\n");
}

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
	uint32_t boot_flash = *(__IO uint32_t *)CALIBRATION_PAGE_ADDRESS;
	printf("Boot: flash @ 0x%08lX = 0x%08lX\r\n", (unsigned long)CALIBRATION_PAGE_ADDRESS, boot_flash);

	uint8_t step = 1;
	delay_time = 300;
	HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1);
	wait_for_pwm_stable();
			if (pwm_width > 1800)
			{
				esc_calibrate();
				printf("Calibration done, entering main loop...\r\n");
				new_pwm_value_ready = 1;  // Force tính toán delay_time ngay
				HAL_Delay(500);
			} else {
					if (load_calibration_from_flash())
					{
						printf("You have calibrated, let start");
						HAL_Delay(1000);
					} else {
						calibrated = 0;
						while (1)
						{
							printf("load fail\n");
							HAL_Delay(1000);
						}
					}
				}
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		if (new_pwm_value_ready)
					{
							if (pwm_width < pwm_min) pwm_width = pwm_min;
							if (pwm_width > pwm_max) pwm_width = pwm_max;

							uint32_t temp = (uint32_t)(pwm_width - pwm_min) * (DELAY_MAX - DELAY_MIN);
							delay_time = DELAY_MAX - (temp / (pwm_max - pwm_min));

							if (delay_time < DELAY_MIN) delay_time = DELAY_MIN;
							if (delay_time > DELAY_MAX) delay_time = DELAY_MAX;

							new_pwm_value_ready = 0;
					}
			if (calibrated)
			{
					commutate_step(step, 0, 3);
					step++;
					if (step > 6) step = 1;
					delay_us(delay_time); 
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
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4
                          |GPIO_PIN_5|GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA1 PA2 PA3 PA4
                           PA5 PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4
                          |GPIO_PIN_5|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
	GPIO_InitStruct.Pin = GPIO_PIN_0;
	GPIO_InitStruct.Mode = GPIO_MODE_AF_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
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
