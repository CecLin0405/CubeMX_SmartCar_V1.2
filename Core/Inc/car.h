/**
  ******************************************************************************
  * @file    car.h
  * @brief   整车状态数据总结构体。
  *
  *  各硬件模块仍负责自己的底层驱动和内部状态；本模块把各模块当前信息
  *  汇总到全局变量 g_car，便于控制层和调试代码统一访问。
  ******************************************************************************
  */
#ifndef CAR_H
#define CAR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "ir_sensor.h"
#include "servo.h"
#include "motor.h"
#include "encoder.h"
#include "odometry.h"
#include "attitude.h"

/* 左右编码器信息。 */
typedef struct
{
    Encoder_Info_t left;
    Encoder_Info_t right;
} Car_Encoder_t;

/* 各模块初始化结果，可直接用于上电自检打印。 */
typedef struct
{
    HAL_StatusTypeDef servo;
    HAL_StatusTypeDef motor;
    HAL_StatusTypeDef encoder;
    HAL_StatusTypeDef attitude;
} Car_InitStatus_t;

/* 整车总结构体：控制层读取这里的数据，不需要再分别调用各模块 getter。 */
typedef struct
{
    IR_LineInfo_t ir;                 /* 五路红外状态与加权位置。             */
    Servo_Info_t servo;               /* 舵机当前脉宽。                       */
    Motor_Info_t motor;               /* 左右电机当前指令与刹车状态。         */
    Car_Encoder_t encoder;            /* 左右编码器转速、方向和累计量。       */
    Odometry_Data_t odometry;         /* 左右位移、中心位移和累计里程。       */
    Attitude_Info_t attitude;         /* 姿态角和姿态模块状态。               */
    Car_InitStatus_t init_status;     /* 上电时各模块的初始化结果。           */
    uint32_t update_ms;               /* 最近一次 Car_Update() 的系统时间。   */
} Car_t;

/* 全局整车状态变量。定义在 car.c 中，其他文件通过 extern 访问。 */
extern Car_t g_car;

/* 初始化所有模块，并把初始化结果和初始状态写入 g_car。
   电机保持停止，舵机回到标定零位。 */
void Car_Init(void);

/* 将各模块的当前内部状态同步到 g_car，并读取一次红外传感器。
   本函数只负责汇总，不执行编码器采样或姿态积分；App_Loop() 在每个
   调度周期更新完模块后调用它。 */
void Car_Update(void);

#ifdef __cplusplus
}
#endif

#endif /* CAR_H */
