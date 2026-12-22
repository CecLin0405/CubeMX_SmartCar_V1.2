/**
  ******************************************************************************
  * @file    servo.h
  * @brief   SG90 类 PWM 舵机控制，使用 TIM1 通道 1（PA8）。
  *
  *  TIM1 计数频率为 1 MHz，ARR = 19999，因此比较值直接等于脉宽微秒数，
  *  PWM 周期为 20 ms（50 Hz）。
  ******************************************************************************
  */
#ifndef SERVO_H
#define SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "tim.h"

#define SERVO_TIM_HANDLE                 (&htim1)
#define SERVO_TIM_CHANNEL                TIM_CHANNEL_1

/* 脉宽标定。零位/中位脉宽与几何中点分开定义，因为安装夹爪后必须
   根据实际机械结构标定零位。 */
#define SERVO_PULSE_MIN_US               500U
#define SERVO_PULSE_ZERO_US              1500U
#define SERVO_PULSE_MAX_US               2500U

/* 围绕标定零位的软件角度限位。正方向朝向 SERVO_PULSE_MAX_US。
   安装夹爪前，请确保这些角度位于机构的机械安全行程内。 */
#define SERVO_ANGLE_MIN_DEG              (-90.0f)
#define SERVO_ANGLE_ZERO_DEG             0.0f
#define SERVO_ANGLE_MAX_DEG              90.0f
#define SERVO_PULSE_ROUND_HALF           0.5f

/* 舵机当前输出脉宽信息。 */
typedef struct
{
    uint16_t pulse_us;
} Servo_Info_t;

/* 启动 TIM1 CH1 PWM 并移动到标定后的零位脉宽。 */
HAL_StatusTypeDef Servo_Init(void);

/* 设置微秒级脉宽，超出 MIN..MAX 时自动钳位。 */
void Servo_SetPulseUs(uint16_t pulse_us);

/* 设置角度（度），先按 SERVO_ANGLE_MIN_DEG..SERVO_ANGLE_MAX_DEG 钳位，
   再以标定零位为界分段线性换算为脉宽。 */
void Servo_SetAngleDeg(float angle_deg);

/* 读取本次驱动最后使用的脉宽。 */
uint16_t Servo_GetPulseUs(void);

/* 读取舵机信息结构体。info 为 NULL 时不做任何操作。 */
void Servo_GetInfo(Servo_Info_t *info);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_H */
