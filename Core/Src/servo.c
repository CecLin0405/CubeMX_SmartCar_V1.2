/**
  ******************************************************************************
  * @file    servo.c
  * @brief   SG90 类 PWM 舵机控制，使用 TIM1 通道 1。
  ******************************************************************************
  */
#include "servo.h"
#include <stddef.h>

/* 当前输出的脉宽，单位微秒 */
static uint16_t s_servo_pulse_us = SERVO_PULSE_ZERO_US;

HAL_StatusTypeDef Servo_Init(void)
{
    /* 使能输出前先写入中位比较值，保证第一个 PWM 脉冲就是标定后的零位位置。*/
    Servo_SetPulseUs(SERVO_PULSE_ZERO_US);

    /* 启动 TIM1 的 PWM 输出 */
    return HAL_TIM_PWM_Start(SERVO_TIM_HANDLE, SERVO_TIM_CHANNEL);
}

void Servo_SetPulseUs(uint16_t pulse_us)
{
    /* 先把脉宽限制在安全范围，防止舵机撞机械限位 */
    if (pulse_us < SERVO_PULSE_MIN_US)
    {
        pulse_us = SERVO_PULSE_MIN_US;
    }
    else if (pulse_us > SERVO_PULSE_MAX_US)
    {
        pulse_us = SERVO_PULSE_MAX_US;
    }

    /* 记录当前脉宽，并写入比较寄存器改变 PWM */
    s_servo_pulse_us = pulse_us;
    __HAL_TIM_SET_COMPARE(SERVO_TIM_HANDLE, SERVO_TIM_CHANNEL, (uint32_t)pulse_us);
}

void Servo_SetAngleDeg(float angle_deg)
{
    float zero_angle = SERVO_ANGLE_ZERO_DEG;
    float pulse_us;

    /* 先把角度限制在软件限位内 */
    if (angle_deg < SERVO_ANGLE_MIN_DEG)
    {
        angle_deg = SERVO_ANGLE_MIN_DEG;
    }
    else if (angle_deg > SERVO_ANGLE_MAX_DEG)
    {
        angle_deg = SERVO_ANGLE_MAX_DEG;
    }

    /* 以标定零位为界，对两侧分别做线性映射。这样即使机械零位不是
       1500 us，零位脉宽也能保持准确。 */
    /* 负角度：从最小角度往零位做线性换算 */
    if (angle_deg < zero_angle)
    {
        float span_deg = zero_angle - SERVO_ANGLE_MIN_DEG;
        float span_us = (float)SERVO_PULSE_ZERO_US - (float)SERVO_PULSE_MIN_US;

        if (span_deg > 0.0f)
        {
            pulse_us = (float)SERVO_PULSE_MIN_US +
                       (((angle_deg - SERVO_ANGLE_MIN_DEG) / span_deg) * span_us);
        }
        else
        {
            pulse_us = (float)SERVO_PULSE_ZERO_US;
        }
    }
    /* 正角度：从零位往最大角度做线性换算 */
    else if (angle_deg > zero_angle)
    {
        float span_deg = SERVO_ANGLE_MAX_DEG - zero_angle;
        float span_us = (float)SERVO_PULSE_MAX_US - (float)SERVO_PULSE_ZERO_US;

        if (span_deg > 0.0f)
        {
            pulse_us = (float)SERVO_PULSE_ZERO_US +
                       (((angle_deg - zero_angle) / span_deg) * span_us);
        }
        else
        {
            pulse_us = (float)SERVO_PULSE_ZERO_US;
        }
    }
    else
    {
        /* 正好是零角度，直接给零位脉宽 */
        pulse_us = (float)SERVO_PULSE_ZERO_US;
    }

    /* 浮点换算后可能越界，再限一次 */
    if (pulse_us < (float)SERVO_PULSE_MIN_US)
    {
        pulse_us = (float)SERVO_PULSE_MIN_US;
    }
    else if (pulse_us > (float)SERVO_PULSE_MAX_US)
    {
        pulse_us = (float)SERVO_PULSE_MAX_US;
    }

    /* 四舍五入后真正写到舵机 */
    Servo_SetPulseUs((uint16_t)(pulse_us + SERVO_PULSE_ROUND_HALF));
}

/* 返回当前脉宽 */
uint16_t Servo_GetPulseUs(void)
{
    return s_servo_pulse_us;
}

/* 把当前脉宽打包给 g_car */
void Servo_GetInfo(Servo_Info_t *info)
{
    if (info != NULL)
    {
        info->pulse_us = s_servo_pulse_us;
    }
}
