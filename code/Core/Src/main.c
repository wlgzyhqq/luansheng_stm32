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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "value.h"
#include "task.h"
#include "pi_uart.h"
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
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/*
 * HX711 称重: 数据线 DOUT = PC1, 时钟线 SCK = PA11。
 * 结果写入全局变量 weight(单位 g, 定义在 value.c)。
 *
 * 处理思路(简单直接, 不做复杂滤波):
 *   1) 上电后先读 20 个数求平均作为零点, 这 20 个数不输出重量;
 *      零点每次上电只算一次, 之后不再改变;
 *   2) 之后的读数减零点换算成克, 负数一律当 0;
 *   3) 读数 <= 100g 时示数一律为 0;
 *      连续 5 次都 > 100g 才算"有菜", 输出最近 5 次的加权平均;
 *      之后再连续 5 次都 <= 100g, 示数恢复 0;
 *   4) 结果写入 weight(单位 g), 上报逻辑不变。
 * HX711 是 10Hz 出数(100ms 一个点): 20 点零点约 2s, 5 点确认约 0.5s。 */
#define HX711_COUNTS_PER_GRAM   429.5f  /* 每克对应的 ADC 计数, 换秤/换传感器后要重新标定 */
#define HX711_ZERO_N            20      /* 上电取多少个数的平均作为零点 */
#define HX711_THRESHOLD_G       100     /* 判定门限(克): 不超过它示数一律 0 */
#define HX711_CONFIRM_N         5       /* 连续多少次同向才切换有菜/没菜 */
#define HX711_AVG_N             5       /* 加权平均窗口 */

static int32_t hx711_zero;              /* 零点(ADC 原始计数) */
static int32_t hx711_zero_sum;
static uint8_t hx711_zero_cnt;
static uint8_t hx711_zero_ready;

static int32_t hx711_w[HX711_AVG_N];    /* 最近 5 次的克数 */
static uint8_t hx711_w_idx;

static uint8_t hx711_hi_cnt;            /* 连续超过门限的次数 */
static uint8_t hx711_lo_cnt;            /* 连续不超过门限的次数 */
static uint8_t hx711_loaded;            /* 1 = 现在有菜 */

/* 把这次读数放进环形缓冲, 返回最近 5 次的加权平均(越新权重越大: 1,2,3,4,5) */
static int32_t HX711_WeightedAvg(int32_t grams)
{
  int32_t sum  = 0;
  int32_t wsum = 0;
  uint8_t i;
  uint8_t k;

  hx711_w[hx711_w_idx] = grams;
  hx711_w_idx = (uint8_t)((hx711_w_idx + 1) % HX711_AVG_N);

  for (i = 0; i < HX711_AVG_N; i++)
  {
    k = (uint8_t)((hx711_w_idx + i) % HX711_AVG_N);   /* 从最老到最新 */
    sum  += hx711_w[k] * (int32_t)(i + 1);
    wsum += (int32_t)(i + 1);
  }

  return sum / wsum;
}

static void HX711_Init(void)
{
  GPIO_InitTypeDef pin = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);
  pin.Pin = GPIO_PIN_11;
  pin.Mode = GPIO_MODE_OUTPUT_PP;
  pin.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &pin);

  pin.Pin = GPIO_PIN_1;
  pin.Mode = GPIO_MODE_INPUT;
  pin.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &pin);
}

static void HX711_Update(void)
{
  uint32_t bits = 0;
  uint32_t irq_state;
  int32_t sample;
  int32_t grams;
  int32_t grams_out;
  uint8_t i;

  if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_1) != GPIO_PIN_RESET)
    return;

  /* Keep interruptions from extending SCK high into power-down. */
  irq_state = __get_PRIMASK();
  __disable_irq();
  for (i = 0; i < 25; ++i)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);
    if (i < 24)
      bits = (bits << 1) | (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_1) == GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);
  }
  __set_PRIMASK(irq_state);

  sample = (int32_t)(bits ^ 0x800000u) - 0x800000;

  /* 1) 上电先取 20 个数的平均作为零点, 这段不计入 weight */
  if (!hx711_zero_ready)
  {
    hx711_zero_sum += sample;
    hx711_zero_cnt++;
    if (hx711_zero_cnt >= HX711_ZERO_N)
    {
      hx711_zero = hx711_zero_sum / (int32_t)HX711_ZERO_N;
      hx711_zero_ready = 1;
    }
    return;
  }

  /* 2) 减零点换算成克, 负数一律当 0 */
  grams = (int32_t)((float)(sample - hx711_zero) / HX711_COUNTS_PER_GRAM + 0.5f);
  if (grams < 0) grams = 0;

  /* 3) 连续 5 次超过门限才算有菜, 连续 5 次不超过门限才算拿走 */
  if (grams > HX711_THRESHOLD_G)
  {
    if (hx711_hi_cnt < HX711_CONFIRM_N) hx711_hi_cnt++;
    hx711_lo_cnt = 0;
  }
  else
  {
    if (hx711_lo_cnt < HX711_CONFIRM_N) hx711_lo_cnt++;
    hx711_hi_cnt = 0;
  }

  if (!hx711_loaded && hx711_hi_cnt >= HX711_CONFIRM_N) hx711_loaded = 1;
  if (hx711_loaded && hx711_lo_cnt >= HX711_CONFIRM_N)  hx711_loaded = 0;

  /* 4) 有菜才输出最近 5 次的加权平均, 否则示数就是 0 */
  grams_out = HX711_WeightedAvg(grams);
  weight = hx711_loaded ? grams_out : 0;

  /* 供 task.c 统计称重时段平均值 weight_equal */
  WeightEqual_OnSample(weight);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	
  uint32_t tick;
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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  MX_TIM8_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM5_Init();
  MX_UART4_Init();
  MX_UART5_Init();
  /* USER CODE BEGIN 2 */
  HX711_Init();
	INIT_ALL();
  PiUart_Init();
  tick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 50Hz 任务调度 */
    if (HAL_GetTick() - tick < TASK_PERIOD_MS) continue;
    tick = HAL_GetTick();

    Task_Uart1();
    Task_Process();

    HX711_Update();
    PiUart_Process();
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

#ifdef  USE_FULL_ASSERT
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
