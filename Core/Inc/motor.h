/**
  ******************************************************************************
  * @file    motor.h
  * @brief   基于 TIM4 通道 1..4 的双路 AT8236 电机驱动。
  *
  *  电机 A（左后轮）：TIM4_CH1/CH2 = AIN1/AIN2 = PB6/PB7
  *  电机 B（右后轮）：TIM4_CH3/CH4 = BIN1/BIN2 = PB8/PB9
  *
  *  快衰减驱动方式：
  *    PWM 为正：IN1 = PWM，IN2 = 0  （正转）
  *    PWM 为负：IN1 = 0，  IN2 = PWM（反转）
  *    PWM 为 0：IN1 = 0，  IN2 = 0  （滑行）
  *    刹车：    IN1 = 1，  IN2 = 1
  ******************************************************************************
  */
#ifndef MOTOR_H
#define MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "tim.h"

#define MOTOR_TIM_HANDLE                 (&htim4)
#define MOTOR_PWM_MAX                    3599U
#define MOTOR_PWM_ZERO                   0U

/* 置 1 可在不改接线的情况下翻转该轮子的软件方向。
   正指令必须始终表示“小车前进”。 */
#define MOTOR_LEFT_INVERT                0U
#define MOTOR_RIGHT_INVERT               0U

/* TIM4 通道映射。除非接线改变，否则不要修改。 */
#define MOTOR_LEFT_IN1_CHANNEL           TIM_CHANNEL_1
#define MOTOR_LEFT_IN2_CHANNEL           TIM_CHANNEL_2
#define MOTOR_RIGHT_IN1_CHANNEL          TIM_CHANNEL_3
#define MOTOR_RIGHT_IN2_CHANNEL          TIM_CHANNEL_4

/* 刹车时两路输入都输出约 100% 高电平。CCR = ARR 是合法的最大比较值。
   通常建议只使用短时刹车脉冲。 */
#define MOTOR_BRAKE_LEVEL                MOTOR_PWM_MAX

/* 占空比接口使用的限幅参数。 */
#define MOTOR_DUTY_MIN_PERCENT           (-100.0f)
#define MOTOR_DUTY_MAX_PERCENT           100.0f
#define MOTOR_DUTY_FULL_SCALE            100.0f
#define MOTOR_DUTY_ROUND_HALF            0.5f

typedef enum
{
    MOTOR_LEFT = 0,
    MOTOR_RIGHT = 1,
    MOTOR_ID_COUNT = 2
} Motor_Id_t;

/* 电机当前指令信息。PWM 为逻辑指令：正值前进、负值反转、0 滑行。
   刹车标志为 1 时，对应电机两路输入同时为高。 */
typedef struct
{
    int16_t left_pwm;
    int16_t right_pwm;
    uint8_t left_brake;
    uint8_t right_brake;
} Motor_Info_t;

/* 启动 TIM4 的四路 PWM，并输出滑行指令（PWM 为 0）。 */
HAL_StatusTypeDef Motor_Init(void);

/* 有符号 PWM 指令，范围 -MOTOR_PWM_MAX..+MOTOR_PWM_MAX。
   正值 = 正转，负值 = 反转，0 = 滑行。 */
void Motor_SetPwm(int16_t left_pwm, int16_t right_pwm);
void Motor_SetPwmOne(Motor_Id_t motor, int16_t pwm);

/* 与上面相同的接口，使用 -100..+100 的百分比，内部换算为有符号 PWM。 */
void Motor_SetDuty(float left_percent, float right_percent);
void Motor_SetDutyOne(Motor_Id_t motor, float percent);

/* 两路电机通道全部关闭：自由滑行。 */
void Motor_Coast(void);

/* 两路 H 桥输入同时为高：短时刹车。只建议短时间使用，
   不要让两路输入长时间同时为高。 */
void Motor_Brake(void);

/* 读取最近一次电机控制指令。info 为 NULL 时不做任何操作。 */
void Motor_GetInfo(Motor_Info_t *info);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_H */
