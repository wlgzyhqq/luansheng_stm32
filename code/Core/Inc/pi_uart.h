#ifndef __PI_UART_H
#define __PI_UART_H

#include "main.h"

/*
 * 树莓派数据上报: UART5 (PC12 TX / PD2 RX, 115200 8N1)
 * 50Hz 二进制定长帧, 小端序, 每帧 34 字节:
 *
 * 偏移 长度 字段
 *  0    2   帧头 0xA5 0x5A
 *  2    1   协议版本, 当前 2
 *  3    1   标志位
 *            bit0 重量有效(wv)      bit1 z2 2号步进转动中
 *            bit2 z3 3号步进转动中   bit3 lbl 贴标机命令脉冲
 *            bit4 g6  bit5 g8  bit6 a15  bit7 c3 (1=对应器件打开)
 *  4    2   seq  u16 帧序号
 *  6    4   ms   u32 HAL_GetTick()
 * 10    2   w    i16 重量(g), 无效时 INT16_MIN
 * 12    2   we   i16 称重时段平均重量(g)
 * 14    2   t    i16 温度 x10(0.1℃), 无效时 INT16_MIN
 * 16    4   a1   i32 1 号编码器角度 x10(0.1°)
 * 20    4   a2   i32 2 号编码器角度 x10(0.1°)
 * 24    4   a3   i32 3 号编码器角度 x10(0.1°)
 * 28    2   n    u16 计件数
 * 30    1   s2   2 号步进流程状态
 * 31    1   s3   3 号步进流程状态
 * 32    1   s1   1 号脉冲步进是否在转: 1=在转, 0=没转
 *                (复用原 ext_state 字节, 封膜流程状态不再上报)
 * 33    1   crc  CRC-8/ATM(多项式 0x07, 初值 0), 覆盖字节 2..32
 *
 * 50Hz 时约 17 kbps, 单帧发送约 3ms。详细说明见 pi/README.md
 */

#define PI_FRAME_MAGIC0       0xA5U
#define PI_FRAME_MAGIC1       0x5AU
#define PI_FRAME_VERSION      2U
#define PI_FRAME_SIZE         34U

/* 上报周期(ms): 20ms 一帧 -> 50Hz */
#define PI_SEND_PERIOD_MS     20U

/* 向贴标机发送串口数据后, 对应标志保持为 1 的时长(ms) */
#define PI_TX_PULSE_MS        1000U

/* 标志位定义 */
#define PI_FLAG_WEIGHT_VALID  0x01U
#define PI_FLAG_Z2_RUN        0x02U   /* 1 = 2 号闭环步进正在转动 */
#define PI_FLAG_Z3_RUN        0x04U   /* 1 = 3 号闭环步进正在转动 */
#define PI_FLAG_LABEL_TX      0x08U
#define PI_FLAG_G6            0x10U
#define PI_FLAG_G8            0x20U
#define PI_FLAG_A15           0x40U
#define PI_FLAG_C3            0x80U

void PiUart_Init(void);
void PiUart_Process(void);

#endif
