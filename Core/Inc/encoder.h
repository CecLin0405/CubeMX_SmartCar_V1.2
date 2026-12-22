/**
  ******************************************************************************
  * @file    encoder.h
  * @brief   TIM2/TIM3 正交编码器读取、转速与累计圈数统计。
  *
  *  左编码器：TIM2 CH1/CH2 = PA0/PA1
  *  右编码器：TIM3 CH1/CH2 = PA6/PA7
  *
  *  编码器模式 TI1+TI2 对四个边沿计数（四倍频）。定时器为 16 位，
  *  计数到 65536 后回绕，因此使用有符号 16 位模运算计算增量，
  *  再累加到 32 位总量中。
  ******************************************************************************
  */
#ifndef ENCODER_H
#define ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "tim.h"

#define ENCODER_LEFT_TIM_HANDLE          (&htim2)
#define ENCODER_RIGHT_TIM_HANDLE         (&htim3)

/* 硬件计数周期：TIM2/TIM3 的 ARR = 65535，共 65536 个状态。 */
#define ENCODER_COUNTER_MODULO           65536
#define ENCODER_COUNTER_HALF             32768

/* GA25-370 编码器参数。使用转速或里程参与控制前，请对照电机铭牌
   核对 ENCODER_GEAR_RATIO。 */
#define ENCODER_PPR                      11.0f  /* 编码器每转基础脉冲数，11 线 */
#define ENCODER_GEAR_RATIO               21.3f  /* 记得拿到电机实际测量减速比 */
#define ENCODER_QUADRATURE_MULTIPLIER    4.0f   /* 正交编码器四倍频；A、B 两相共计算 4 个边沿 */
#define ENCODER_COUNTS_PER_OUTPUT_REV    \
(ENCODER_PPR * ENCODER_GEAR_RATIO * ENCODER_QUADRATURE_MULTIPLIER) /* 输出轴每转一圈的编码器计数 */

/* 如果某侧轮子的计数方向与“小车前进”相反，请将对应宏置 1。 */
#define ENCODER_LEFT_INVERT              0U
#define ENCODER_RIGHT_INVERT             0U

/* 转速绝对值低于该阈值时，按停止处理。 */
#define ENCODER_SPEED_STOP_RPM           0.5f

/* 一分钟对应的毫秒数，用于 RPM 换算。 */
#define ENCODER_MS_PER_MINUTE            60000.0f

/* 给编码设的ID */
typedef enum
{
    ENCODER_LEFT = 0,
    ENCODER_RIGHT = 1,
    ENCODER_ID_COUNT = 2  /* 总数 */
} Encoder_Id_t;

/* 编码器正反 */
typedef enum
{
    ENCODER_DIRECTION_REVERSE = -1,
    ENCODER_DIRECTION_STOP = 0,
    ENCODER_DIRECTION_FORWARD = 1
} Encoder_Direction_t;

typedef struct
{
    int32_t delta_counts;        /* 自上次更新以来累计的计数增量。                */
    int32_t total_counts;        /* 自 Encoder_Init() 以来的有符号累计计数。      */
    float total_revolutions;     /* 有符号的输出轴（车轮）累计圈数。              */
    float speed_rpm;             /* 有符号的输出轴转速，单位 RPM。                */
    Encoder_Direction_t direction; /* +1 正转，-1 反转，0 停止。                  */
} Encoder_Info_t;

/* 启动 TIM2/TIM3 编码器接口，清零计数器并清除全部状态。 */
HAL_StatusTypeDef Encoder_Init(void);

/* 读取两路计数器并更新转速、方向和累计量。建议按固定周期调用，
   例如每 10 ms 一次。内部用 HAL_GetTick() 测量实际经过的毫秒数，
   因此调用延迟时也能正确处理。 */
void Encoder_Update(void);

/* 查询接口。无效的 id 返回 NULL、0 或 STOP。 */
const Encoder_Info_t *Encoder_GetInfo(Encoder_Id_t encoder);
int32_t Encoder_GetDeltaCounts(Encoder_Id_t encoder);
int32_t Encoder_GetTotalCounts(Encoder_Id_t encoder);
float Encoder_GetSpeedRpm(Encoder_Id_t encoder);
Encoder_Direction_t Encoder_GetDirection(Encoder_Id_t encoder);
float Encoder_GetTotalRevolutions(Encoder_Id_t encoder);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_H */
