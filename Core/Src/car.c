/**
  ******************************************************************************
  * @file    car.c
  * @brief   整车状态数据总结构体与全局变量定义。
  ******************************************************************************
  */
#include "car.h"
#include <stddef.h>
#include <string.h>

/* 全局整车信息，其他文件包含 car.h 后可以直接读 g_car */
Car_t g_car;

/* 初始化车，需要在App_Init里调用 */
void Car_Init(void)
{
    /* 清空原来的内存，相当于初始化0  */
    memset(&g_car, 0, sizeof(g_car));

    /* 硬件模块初始化 */
    g_car.init_status.servo = Servo_Init();
    g_car.init_status.motor = Motor_Init();
    g_car.init_status.encoder = Encoder_Init();
    /* 里程计初始化 */
    Odometry_Init();

    /* Attitude_Init() 同时完成 MPU-6500 初始化和陀螺仪零偏校准。
       校准期间小车必须保持静止。 */
    g_car.init_status.attitude = Attitude_Init();

    /* 初始化完先同步一次，保证全局结构体现在就能用 */
    Car_Update();
}

/* 把各模块当前状态统一收进 g_car */
void Car_Update(void)
{
    const Encoder_Info_t *left = Encoder_GetInfo(ENCODER_LEFT);
    const Encoder_Info_t *right = Encoder_GetInfo(ENCODER_RIGHT);

    /* 红外、舵机、电机直接取当前状态 */
    IR_ReadAndParse(&g_car.ir);
    Servo_GetInfo(&g_car.servo);
    Motor_GetInfo(&g_car.motor);

    /* 编码器拿到有效指针才复制 */
    if (left != NULL)
    {
        g_car.encoder.left = *left;
    }
    if (right != NULL)
    {
        g_car.encoder.right = *right;
    }

    /* 里程和姿态也是直接复制 */
    Odometry_Get(&g_car.odometry);
    Attitude_GetInfo(&g_car.attitude);
    /* 记录这次汇总的时间 */
    g_car.update_ms = HAL_GetTick();
}
