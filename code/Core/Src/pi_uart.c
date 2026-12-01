/* 树莓派数据上报: UART5 -> USB 转 TTL -> 树莓派
 * 50Hz 二进制定长帧 + CRC8, 只用查询方式发送, 不占用中断 */

#include "pi_uart.h"
#include "usart.h"
#include "value.h"
#include "pt100_uart.h"
#include "zdt.h"

static uint32_t pi_last_tick;
static uint16_t pi_seq;

/* float -> 0.1 单位整数, 避免在单片机上格式化浮点(%f); 超出 int32 时饱和 */
static int32_t Pi_ToTenths(float v)
{
  float x = v * 10.0f + (v >= 0.0f ? 0.5f : -0.5f);

  if (x >= 2147483647.0f)  return INT32_MAX;
  if (x <= -2147483648.0f) return INT32_MIN;
  return (int32_t)x;
}

/* 最近 pulse_ms 内是否发生过发送(时间戳为 0 表示上电后还没发过) */
static uint8_t Pi_TxActive(uint32_t last_tick, uint32_t now, uint32_t pulse_ms)
{
  return (last_tick != 0U && (uint32_t)(now - last_tick) < pulse_ms) ? 1U : 0U;
}

static int16_t Pi_ClampI16(int32_t v)
{
  if (v > INT16_MAX) return INT16_MAX;
  if (v < INT16_MIN) return INT16_MIN;
  return (int16_t)v;
}

/* 小端写入 */
static void Pi_PutU16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)(v >> 8);
}

static void Pi_PutU32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
  p[2] = (uint8_t)((v >> 16) & 0xFFU);
  p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

/* CRC-8/ATM: 多项式 0x07, 初值 0 */
static uint8_t Pi_Crc8(const uint8_t *data, uint8_t len)
{
  uint8_t crc = 0U;
  uint8_t i, b;

  for (i = 0U; i < len; i++)
  {
    crc ^= data[i];
    for (b = 0U; b < 8U; b++)
    {
      crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
    }
  }

  return crc;
}

void PiUart_Init(void)
{
  pi_last_tick = HAL_GetTick() - PI_SEND_PERIOD_MS;
  pi_seq       = 0;
}

void PiUart_Process(void)
{
  uint8_t  buf[PI_FRAME_SIZE];
  uint32_t now = HAL_GetTick();
  int32_t  w;
  int32_t  temp_tenths;
  uint8_t  flags = 0U;
  uint8_t  i;
  uint8_t  crc;

  if ((uint32_t)(now - pi_last_tick) < PI_SEND_PERIOD_MS) return;
  pi_last_tick = now;

  w = weight;
  if (w != INT32_MIN) flags |= PI_FLAG_WEIGHT_VALID;

  /* 2/3 号闭环步进正在转动(按 脉冲数/速度 估算) -> bit1/bit2 = 1 */
  if (Zdt_IsBusy(ZDT_ADDR2)) flags |= PI_FLAG_Z2_RUN;
  if (Zdt_IsBusy(ZDT_ADDR3)) flags |= PI_FLAG_Z3_RUN;
  if (Pi_TxActive(label_last_tx_tick, now, PI_TX_PULSE_MS)) flags |= PI_FLAG_LABEL_TX;

  /* 输出口电平: 1=对应器件打开 */
  if (HAL_GPIO_ReadPin(OUT_AUX1_PORT, OUT_AUX1_PIN) == GPIO_PIN_SET) flags |= PI_FLAG_G6;
  if (HAL_GPIO_ReadPin(OUT_AUX2_PORT, OUT_AUX2_PIN) == GPIO_PIN_SET) flags |= PI_FLAG_G8;
  if (HAL_GPIO_ReadPin(PUMP_PORT, PUMP_PIN) == GPIO_PIN_SET)         flags |= PI_FLAG_A15;
  if (HAL_GPIO_ReadPin(FAN_PORT, FAN_PIN) == GPIO_PIN_SET)           flags |= PI_FLAG_C3;

  i = 0U;
  buf[i++] = PI_FRAME_MAGIC0;
  buf[i++] = PI_FRAME_MAGIC1;
  buf[i++] = PI_FRAME_VERSION;
  buf[i++] = flags;

  Pi_PutU16(&buf[i], pi_seq); i += 2U;
  Pi_PutU32(&buf[i], now); i += 4U;

  Pi_PutU16(&buf[i], (uint16_t)Pi_ClampI16(w)); i += 2U;
  Pi_PutU16(&buf[i], (uint16_t)Pi_ClampI16(weight_equal)); i += 2U;

  temp_tenths = pt100_temperature_valid ? Pi_ToTenths(pt100_temperature_c) : INT16_MIN;
  Pi_PutU16(&buf[i], (uint16_t)Pi_ClampI16(temp_tenths)); i += 2U;

  Pi_PutU32(&buf[i], (uint32_t)Pi_ToTenths(angle1)); i += 4U;
  Pi_PutU32(&buf[i], (uint32_t)Pi_ToTenths(angle2)); i += 4U;
  Pi_PutU32(&buf[i], (uint32_t)Pi_ToTenths(angle3)); i += 4U;

  Pi_PutU16(&buf[i], (uint16_t)piece_count); i += 2U;
  buf[i++] = (uint8_t)step2_state;
  buf[i++] = (uint8_t)step3_state;
  /* 复用 ext_state 这个字节: 树莓派改不了, 就用它上报"1 号脉冲步进是否在转"
   * (=1 在转, 0 没转)。封膜流程状态不再上报。 */
  buf[i++] = (uint8_t)(stepper_running ? 1U : 0U);

  /* i 此时为 33, 校验字节放最后; 先算 CRC 再自增, 避免同一表达式里读写 i */
  crc = Pi_Crc8(&buf[2], (uint8_t)(i - 2U));
  buf[i++] = crc;

  pi_seq++;

  HAL_UART_Transmit(&huart5, buf, i, 100);
}
