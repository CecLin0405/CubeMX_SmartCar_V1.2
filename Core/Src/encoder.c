/**
  ******************************************************************************
  * @file    encoder.c
  * @brief   TIM2/TIM3 正交编码器读取、转速与累计圈数统计。
  ******************************************************************************
  */
#include "encoder.h"
#include <stddef.h>

/* 左右编码器对应的定时器 */
static TIM_HandleTypeDef *const s_encoder_timers[ENCODER_ID_COUNT] =
{
    ENCODER_LEFT_TIM_HANDLE,
    ENCODER_RIGHT_TIM_HANDLE
};

/* 每一侧是否需要软件翻转计数方向，机械可能装反 */
static const uint8_t s_encoder_invert[ENCODER_ID_COUNT] =
{
    ENCODER_LEFT_INVERT,
    ENCODER_RIGHT_INVERT
};

/* 保存左右编码器的计算结果和上一次计数 */
static Encoder_Info_t s_encoder_info[ENCODER_ID_COUNT];
static uint16_t s_last_counter[ENCODER_ID_COUNT];
static uint32_t s_last_update_ms;

/* 回绕计算处理 */
static int32_t Encoder_CountDelta(uint16_t current, uint16_t previous)
{
    uint16_t diff;

    /* 无符号 16 位减法可以自然处理正反两个方向的回绕。 */
    diff = (uint16_t)(current - previous);
    /* 差值超过半个周期，说明是反方向回绕，要减掉一整个周期 */
    if (diff >= (uint16_t)ENCODER_COUNTER_HALF)
    {
        return (int32_t)diff - (int32_t)ENCODER_COUNTER_MODULO;
    }
    return (int32_t)diff;
}

/* 初始化编码器计数 */
HAL_StatusTypeDef Encoder_Init(void)
{
    HAL_StatusTypeDef status = HAL_OK;
    uint32_t i;

    /* 两路编码器逐个启动，同时把上次计数和统计结果清零 */
    for (i = 0U; i < (uint32_t)ENCODER_ID_COUNT; i++)
    {
        if (HAL_TIM_Encoder_Start(s_encoder_timers[i], TIM_CHANNEL_ALL) != HAL_OK)
        {
            status = HAL_ERROR;
        }

        __HAL_TIM_SET_COUNTER(s_encoder_timers[i], 0U);
        s_last_counter[i] = 0U;
        s_encoder_info[i].delta_counts = 0;
        s_encoder_info[i].total_counts = 0;
        s_encoder_info[i].total_revolutions = 0.0f;
        s_encoder_info[i].speed_rpm = 0.0f;
        s_encoder_info[i].direction = ENCODER_DIRECTION_STOP;
    }

    /* 记下第一次更新的时间起点 */
    s_last_update_ms = HAL_GetTick();
    return status;
}

/* 更新编码器值并且计算轮速轮方向轮圈数 */
void Encoder_Update(void)
{
    uint32_t now_ms;
    uint32_t dt_ms;

    now_ms = HAL_GetTick();
    /* 同一毫秒内重复调用直接返回，避免 dt=0 时除以零 */
    if (now_ms == s_last_update_ms)
    {
        return;
    }

    /* 算出这次更新实际经过了多久 */
    dt_ms = now_ms - s_last_update_ms;
    s_last_update_ms = now_ms;

    /* 左右编码器逐个更新 */
    for (uint32_t i = 0U; i < (uint32_t)ENCODER_ID_COUNT; i++)
    {
        Encoder_Info_t *info = &s_encoder_info[i];
        uint16_t current;
        int32_t delta;

        /* 读当前计数，算出和上次的差值 */
        current = (uint16_t)__HAL_TIM_GET_COUNTER(s_encoder_timers[i]);
        delta = Encoder_CountDelta(current, s_last_counter[i]);
        s_last_counter[i] = current;

        /* 接线反了就在软件里把方向翻回来 */
        if (s_encoder_invert[i] != 0U)
        {
            delta = -delta;
        }

        /* 累加总计数，再换算总圈数和当前转速 */
        info->delta_counts = delta;
        info->total_counts += delta;
        info->total_revolutions = (float)info->total_counts /
                                  ENCODER_COUNTS_PER_OUTPUT_REV;
        info->speed_rpm = ((float)delta / ENCODER_COUNTS_PER_OUTPUT_REV) *
                          (ENCODER_MS_PER_MINUTE / (float)dt_ms);

        /* 死区 低于停止阈值就当作停转，避免静止时方向乱跳 */
        if (info->speed_rpm > ENCODER_SPEED_STOP_RPM)
        {
            info->direction = ENCODER_DIRECTION_FORWARD;
        }
        else if (info->speed_rpm < -ENCODER_SPEED_STOP_RPM)
        {
            info->direction = ENCODER_DIRECTION_REVERSE;
        }
        else
        {
            info->speed_rpm = 0.0f;
            info->direction = ENCODER_DIRECTION_STOP;
        }
    }
}

/* 按编号取左右编码器数据，编号不对就返回空指针 */
const Encoder_Info_t *Encoder_GetInfo(Encoder_Id_t encoder)
{
    if ((uint32_t)encoder >= (uint32_t)ENCODER_ID_COUNT)
    {
        return NULL;
    }
    return &s_encoder_info[encoder];
}

/* 下面几个函数是单项查询，方便控制层直接取某个值 */
int32_t Encoder_GetDeltaCounts(Encoder_Id_t encoder)
{
    const Encoder_Info_t *info = Encoder_GetInfo(encoder);
    return (info != NULL) ? info->delta_counts : 0;
}

int32_t Encoder_GetTotalCounts(Encoder_Id_t encoder)
{
    const Encoder_Info_t *info = Encoder_GetInfo(encoder);
    return (info != NULL) ? info->total_counts : 0;
}

float Encoder_GetSpeedRpm(Encoder_Id_t encoder)
{
    const Encoder_Info_t *info = Encoder_GetInfo(encoder);
    return (info != NULL) ? info->speed_rpm : 0.0f;
}

Encoder_Direction_t Encoder_GetDirection(Encoder_Id_t encoder)
{
    const Encoder_Info_t *info = Encoder_GetInfo(encoder);
    return (info != NULL) ? info->direction : ENCODER_DIRECTION_STOP;
}

float Encoder_GetTotalRevolutions(Encoder_Id_t encoder)
{
    const Encoder_Info_t *info = Encoder_GetInfo(encoder);
    return (info != NULL) ? info->total_revolutions : 0.0f;
}
