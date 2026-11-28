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
 */
static int32_t hx711_tare;
static uint8_t hx711_has_tare;

/* 每克对应的 ADC 计数, 换秤/换传感器后需要重新标定 */
#define HX711_COUNTS_PER_GRAM   429.5f

/* 重量处理参数: 上海青称重只有"有菜/没菜"两种状态,
 * 目标是滤掉高频抖动, 但保住"放上/拿走"那个台阶, 所以用 中值 + 滑动平均:
 *   中值  -> 剔除孤立的尖峰(单点跳变), 台阶不会被抹平
 *   平均  -> 再压一次高频噪声, 窗口短所以响应不慢
 * HX711 是 10Hz 出数, 5 点中值 + 4 点平均, 从放上菜到读数稳定约 0.7s。 */
#define HX711_DEAD_ZONE_G       5.0f    /* 死区: 绝对值小于该值(g)当作 0, 滤掉空秤抖动 */
#define HX711_MEDIAN_N          5       /* 中值窗口(用奇数), 越大越抗尖峰但台阶延迟越大 */
#define HX711_AVG_N             4       /* 滑动平均窗口, 越大越平滑但越迟钝 */

static float   hx711_med[HX711_MEDIAN_N];
static float   hx711_avg[HX711_AVG_N];
static uint8_t hx711_med_idx;
static uint8_t hx711_avg_idx;

/* 中值: 窗口很小, 直接插入排序取中间值 */
static float HX711_Median(float v)
{
  float tmp[HX711_MEDIAN_N];
  float key;
  uint8_t i, j;

  hx711_med[hx711_med_idx] = v;
  hx711_med_idx = (uint8_t)((hx711_med_idx + 1) % HX711_MEDIAN_N);

  for (i = 0; i < HX711_MEDIAN_N; i++) tmp[i] = hx711_med[i];

  for (i = 1; i < HX711_MEDIAN_N; i++)
  {
    key = tmp[i];
    for (j = i; j > 0 && tmp[j - 1] > key; j--) tmp[j] = tmp[j - 1];
    tmp[j] = key;
  }

  return tmp[HX711_MEDIAN_N / 2];
}

/* 滑动平均 */
static float HX711_Average(float v)
{
  float sum = 0.0f;
  uint8_t i;

  hx711_avg[hx711_avg_idx] = v;
  hx711_avg_idx = (uint8_t)((hx711_avg_idx + 1) % HX711_AVG_N);

  for (i = 0; i < HX711_AVG_N; i++) sum += hx711_avg[i];

  return sum / (float)HX711_AVG_N;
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
  float   sample_g;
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
  if (!hx711_has_tare)
  {
    hx711_tare = sample;
    hx711_has_tare = 1;
  }

  /* 换算成克 */
  sample_g = (float)(sample - hx711_tare) / HX711_COUNTS_PER_GRAM;

  /* 1) 死区: 很小的数据(空秤抖动)当作 0 */
  if (sample_g < HX711_DEAD_ZONE_G && sample_g > -HX711_DEAD_ZONE_G) sample_g = 0.0f;

  /* 2) 负值(包括偶发的 -400 尖峰)整笔丢弃, 不参与滤波 */
  if (sample_g < 0.0f) return;

  /* 3) 中值滤波: 剔除孤立尖峰, 保住台阶 */
  sample_g = HX711_Median(sample_g);

  /* 4) 滑动平均: 压掉高频抖动, 四舍五入到克 */
  weight = (int32_t)(HX711_Average(sample_g) + 0.5f);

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
