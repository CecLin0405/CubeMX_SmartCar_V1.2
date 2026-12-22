/**
  ******************************************************************************
  * @file    motor.c
  * @brief   基于 TIM4 通道 1..4 的双路 AT8236 电机驱动。
  ******************************************************************************
  */
#include "motor.h"
#include <stddef.h>

/* 记录当前电机指令，供 g_car 汇总 */
static Motor_Info_t s_motor_info;

/* 把 PWM 指令限制在合法范围 */
static int16_t Motor_ClampPwm(int16_t pwm)
{
    if (pwm > (int16_t)MOTOR_PWM_MAX)
    {
        return (int16_t)MOTOR_PWM_MAX;
    }
    if (pwm < -(int16_t)MOTOR_PWM_MAX)
    {
        return -(int16_t)MOTOR_PWM_MAX;
    }
    return pwm;
}

static void Motor_ApplyOne(Motor_Id_t motor, int16_t pwm)
{
    uint32_t in1_channel;
    uint32_t in2_channel;
    uint8_t invert = 0U;

    /* 先选出对应电机的两个 H 桥输入通道和方向翻转标志 */
    if (motor == MOTOR_LEFT)
    {
        in1_channel = MOTOR_LEFT_IN1_CHANNEL;
        in2_channel = MOTOR_LEFT_IN2_CHANNEL;
        invert = MOTOR_LEFT_INVERT;
    }
    else if (motor == MOTOR_RIGHT)
    {
        in1_channel = MOTOR_RIGHT_IN1_CHANNEL;
        in2_channel = MOTOR_RIGHT_IN2_CHANNEL;
        invert = MOTOR_RIGHT_INVERT;
    }
    else
    {
        /* 电机编号不对，直接不动作 */
        return;
    }

    /* 先限幅，后面的计算都在安全范围内 */
    pwm = Motor_ClampPwm(pwm);

    /* 记录逻辑指令（翻转前的符号），并清除该轮刹车标志。 */
    if (motor == MOTOR_LEFT)
    {
        s_motor_info.left_pwm = pwm;
        s_motor_info.left_brake = 0U;
    }
    else
    {
        s_motor_info.right_pwm = pwm;
        s_motor_info.right_brake = 0U;
    }

    /* 接线反了就在这里把符号翻回来 */
    if (invert != 0U)
    {
        pwm = (int16_t)(-pwm);
    }

    if (pwm >= 0)
    {
        /* 正转：IN1 给 PWM，IN2 给 0 */
        __HAL_TIM_SET_COMPARE(MOTOR_TIM_HANDLE, in1_channel, (uint32_t)pwm);
        __HAL_TIM_SET_COMPARE(MOTOR_TIM_HANDLE, in2_channel, (uint32_t)MOTOR_PWM_ZERO);
    }
    else
    {
        /* 反转：IN1 给 0，IN2 给 PWM */
        __HAL_TIM_SET_COMPARE(MOTOR_TIM_HANDLE, in1_channel, (uint32_t)MOTOR_PWM_ZERO);
        __HAL_TIM_SET_COMPARE(MOTOR_TIM_HANDLE, in2_channel, (uint32_t)(-pwm));
    }
}

static void Motor_ApplyBrake(Motor_Id_t motor)
{
    uint32_t in1_channel;
    uint32_t in2_channel;

    /* 选出要刹车的电机通道 */
    if (motor == MOTOR_LEFT)
    {
        in1_channel = MOTOR_LEFT_IN1_CHANNEL;
        in2_channel = MOTOR_LEFT_IN2_CHANNEL;
    }
    else if (motor == MOTOR_RIGHT)
    {
        in1_channel = MOTOR_RIGHT_IN1_CHANNEL;
        in2_channel = MOTOR_RIGHT_IN2_CHANNEL;
    }
    else
    {
        return;
    }

    /* 刹车时不再有方向 PWM，只保留刹车标志。 */
    if (motor == MOTOR_LEFT)
    {
        s_motor_info.left_pwm = 0;
        s_motor_info.left_brake = 1U;
    }
    else
    {
        s_motor_info.right_pwm = 0;
        s_motor_info.right_brake = 1U;
    }

    /* 两路输入同时给高，让电机短路刹车 */
    __HAL_TIM_SET_COMPARE(MOTOR_TIM_HANDLE, in1_channel, (uint32_t)MOTOR_BRAKE_LEVEL);
    __HAL_TIM_SET_COMPARE(MOTOR_TIM_HANDLE, in2_channel, (uint32_t)MOTOR_BRAKE_LEVEL);
}

/* 初始化四路电机 PWM */
HAL_StatusTypeDef Motor_Init(void)
{
    HAL_StatusTypeDef status = HAL_OK;

    /* 逐个启动四个通道，有一个失败就记错误 */
    if (HAL_TIM_PWM_Start(MOTOR_TIM_HANDLE, MOTOR_LEFT_IN1_CHANNEL) != HAL_OK)
    {
        status = HAL_ERROR;
    }
    if (HAL_TIM_PWM_Start(MOTOR_TIM_HANDLE, MOTOR_LEFT_IN2_CHANNEL) != HAL_OK)
    {
        status = HAL_ERROR;
    }
    if (HAL_TIM_PWM_Start(MOTOR_TIM_HANDLE, MOTOR_RIGHT_IN1_CHANNEL) != HAL_OK)
    {
        status = HAL_ERROR;
    }
    if (HAL_TIM_PWM_Start(MOTOR_TIM_HANDLE, MOTOR_RIGHT_IN2_CHANNEL) != HAL_OK)
    {
        status = HAL_ERROR;
    }

    /* 上电默认滑行，不让车自己动 */
    Motor_Coast();
    return status;
}

/* 左右轮同时下发 PWM 指令 */
void Motor_SetPwm(int16_t left_pwm, int16_t right_pwm)
{
    Motor_ApplyOne(MOTOR_LEFT, left_pwm);
    Motor_ApplyOne(MOTOR_RIGHT, right_pwm);
}

/* 只控制一侧电机 */
void Motor_SetPwmOne(Motor_Id_t motor, int16_t pwm)
{
    Motor_ApplyOne(motor, pwm);
}

/* 用百分比控制左右轮 */
void Motor_SetDuty(float left_percent, float right_percent)
{
    Motor_SetDutyOne(MOTOR_LEFT, left_percent);
    Motor_SetDutyOne(MOTOR_RIGHT, right_percent);
}

void Motor_SetDutyOne(Motor_Id_t motor, float percent)
{
    float pwm;
    int32_t rounded;

    /* 占空比限制在 -100% 到 +100% */
    if (percent < MOTOR_DUTY_MIN_PERCENT)
    {
        percent = MOTOR_DUTY_MIN_PERCENT;
    }
    else if (percent > MOTOR_DUTY_MAX_PERCENT)
    {
        percent = MOTOR_DUTY_MAX_PERCENT;
    }

    /* 百分比换算成 PWM 计数 */
    pwm = percent * ((float)MOTOR_PWM_MAX / MOTOR_DUTY_FULL_SCALE);
    /* 正负分别四舍五入 */
    if (pwm >= 0.0f)
    {
        rounded = (int32_t)(pwm + MOTOR_DUTY_ROUND_HALF);
    }
    else
    {
        rounded = (int32_t)(pwm - MOTOR_DUTY_ROUND_HALF);
    }

    /* 交给统一接口真正输出 */
    Motor_ApplyOne(motor, (int16_t)rounded);
}

/* 两侧滑行：PWM 全为 0 */
void Motor_Coast(void)
{
    Motor_ApplyOne(MOTOR_LEFT, 0);
    Motor_ApplyOne(MOTOR_RIGHT, 0);
}

/* 两侧同时刹车 */
void Motor_Brake(void)
{
    Motor_ApplyBrake(MOTOR_LEFT);
    Motor_ApplyBrake(MOTOR_RIGHT);
}

/* 把当前电机指令复制给查询者 */
void Motor_GetInfo(Motor_Info_t *info)
{
    if (info != NULL)
    {
        *info = s_motor_info;
    }
}
