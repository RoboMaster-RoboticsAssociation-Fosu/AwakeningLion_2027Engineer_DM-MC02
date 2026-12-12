/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Bench test for the series-connected proximity switches.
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
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Bench setting to reject short pulses when the downstream sensor powers the upstream sensor. */
#define PROXIMITY_CONFIRM_MS 20U
#define PROXIMITY_REPORT_MS 250U
/* Match the chassis driver: 130 MHz / 32, with MOSI held low between frames. */
#define WS2812_CHANNEL_BYTES 5U
#define WS2812_RESET_BYTES 32U
#define WS2812_SPI_TIMEOUT_MS 2U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/** Encode eight WS2812 data bits as five SPI bytes, most significant bit first. */
static void encode_led_channel(uint8_t value, uint8_t output[WS2812_CHANNEL_BYTES])
{
  uint64_t encoded = 0U;
  for (uint8_t mask = 0x80U; mask != 0U; mask >>= 1U)
  {
    /* Use the board's existing 11000 / 11100 encoding for 0 / 1. */
    encoded = (encoded << 5U) | (((value & mask) != 0U) ? 0x1CU : 0x18U);
  }
  for (uint8_t byte = 0U; byte < WS2812_CHANNEL_BYTES; ++byte)
  {
    output[byte] = (uint8_t)(encoded >> (8U * (WS2812_CHANNEL_BYTES - 1U - byte)));
  }
}

/** Set the board's WS2812B green at rest and red on confirmed detection. */
static HAL_StatusTypeDef set_proximity_indicator(bool detected)
{
  /* Use the same GRB frame and trailing zero bytes as the chassis green lamp. */
  uint8_t frame[3U * WS2812_CHANNEL_BYTES + WS2812_RESET_BYTES] = {0U};
  encode_led_channel(detected ? 0U : 255U, &frame[0]);
  encode_led_channel(detected ? 255U : 0U, &frame[WS2812_CHANNEL_BYTES]);
  encode_led_channel(0U, &frame[2U * WS2812_CHANNEL_BYTES]);

  /* Keep the UART ISR from interrupting the polling SPI frame. SysTick still bounds the timeout. */
  const uint32_t uart_irq_enabled = NVIC_GetEnableIRQ(UART7_IRQn);
  HAL_NVIC_DisableIRQ(UART7_IRQn);
  const HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi6, frame, (uint16_t)sizeof(frame),
                                                   WS2812_SPI_TIMEOUT_MS);
  if (uart_irq_enabled != 0U)
  {
    HAL_NVIC_EnableIRQ(UART7_IRQn);
  }
  return status;
}

/** Queue a UART7 status line without delaying the GPIO sampling loop. */
static bool report_proximity_status(GPIO_PinState level, bool detected)
{
  /* Keep each transmit buffer unchanged until the asynchronously serviced transfer completes. */
  static uint8_t released[] = "raw=1 both_detected=0\r\n";
  static uint8_t confirming[] = "raw=0 both_detected=0\r\n";
  static uint8_t triggered[] = "raw=0 both_detected=1\r\n";

  if (level == GPIO_PIN_SET)
  {
    return HAL_UART_Transmit_IT(&huart7, released, sizeof(released) - 1U) == HAL_OK;
  }
  if (detected)
  {
    return HAL_UART_Transmit_IT(&huart7, triggered, sizeof(triggered) - 1U) == HAL_OK;
  }
  return HAL_UART_Transmit_IT(&huart7, confirming, sizeof(confirming) - 1U) == HAL_OK;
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
  MX_UART7_Init();
  MX_SPI6_Init();
  /* USER CODE BEGIN 2 */
  uint32_t last_sample_ms = HAL_GetTick();
  uint32_t low_since_ms = 0U;
  uint32_t last_report_ms = last_sample_ms - PROXIMITY_REPORT_MS;
  bool tracking_low = false;
  bool both_detected = false;
  bool indicator_written = false;
  bool indicated_detection = false;
  bool reported_detection = false;
  GPIO_PinState reported_level = GPIO_PIN_SET;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    const uint32_t now_ms = HAL_GetTick();
    if (now_ms == last_sample_ms)
    {
      continue;
    }
    last_sample_ms = now_ms;

    const GPIO_PinState level = HAL_GPIO_ReadPin(PROXIMITY_GPIO_Port, PROXIMITY_Pin);

    if (level == GPIO_PIN_SET)
    {
      /* Either switch released. Clear the result and start over on the next low. */
      both_detected = false;
      tracking_low = false;
    }
    else if (!tracking_low)
    {
      low_since_ms = now_ms;
      tracking_low = true;
    }
    else
    {
      /* Unsigned subtraction keeps the elapsed time valid across the SysTick wrap. */
      both_detected = (now_ms - low_since_ms) >= PROXIMITY_CONFIRM_MS;
    }

    /* Write at startup or on a state change, retrying failed writes on the next sample. */
    if ((!indicator_written || both_detected != indicated_detection) &&
        set_proximity_indicator(both_detected) == HAL_OK)
    {
      indicator_written = true;
      indicated_detection = both_detected;
    }

    /* Report changes promptly and repeat the current state for a newly opened terminal. */
    if ((level != reported_level || both_detected != reported_detection ||
         (now_ms - last_report_ms) >= PROXIMITY_REPORT_MS) &&
        report_proximity_status(level, both_detected))
    {
      reported_level = level;
      reported_detection = both_detected;
      last_report_ms = now_ms;
    }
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
  RCC_OscInitStruct.PLL.PLLM = 3;
  RCC_OscInitStruct.PLL.PLLN = 65;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 4;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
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
