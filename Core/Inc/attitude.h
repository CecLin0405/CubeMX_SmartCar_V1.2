/**
  ******************************************************************************
  * @file    attitude.h
  * @brief   基于 MPU-6500 加速度计与陀螺仪的横滚/俯仰/偏航姿态解算。
  *
  *  使用六轴 Mahony 互补滤波：陀螺仪积分得到姿态，加速度计修正横滚和
  *  俯仰。由于没有磁力计，偏航角只靠陀螺仪积分，会缓慢漂移；如果应用
  *  需要已知航向，只能在静止时重新清零。
  ******************************************************************************
  */
#ifndef ATTITUDE_H
#define ATTITUDE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "mpu6500.h"

/* 1：使用加速度计修正横滚/俯仰；0：仅使用陀螺仪积分。 */
#define ATTITUDE_USE_ACCEL               1U

/* 1：启动时对陀螺仪采样取平均，估计零速零偏。
   Attitude_Init() 执行期间小车必须保持静止。 */
#define ATTITUDE_CALIBRATE_GYRO          1U
#define ATTITUDE_GYRO_CALIB_SAMPLES      200U
#define ATTITUDE_GYRO_CALIB_DELAY_MS     2U

/* Mahony 增益。Kp 修正倾角，Ki 可学习残余陀螺仪零偏。
   如果加速度计噪声较大，Ki 应保持很小或为 0。 */
#define ATTITUDE_MAHONY_KP               0.5f
#define ATTITUDE_MAHONY_KI               0.0f

/* 加速度计模长超出该范围时视为动态加速度，
   该帧不参与倾角修正。 */
#define ATTITUDE_ACCEL_MIN_G             0.5f
#define ATTITUDE_ACCEL_MAX_G             1.5f

/* 对延迟过大的积分步长进行钳位，避免姿态跳变。 */
#define ATTITUDE_MAX_DT_S                0.1f

#define ATTITUDE_DEG_TO_RAD              0.017453292519943295f
#define ATTITUDE_RAD_TO_DEG              57.29577951308232f
#define ATTITUDE_UNIT_LIMIT              1.0f

/* 安装方向符号。如果某个传感器轴相对车体反向，把对应符号改为 -1.0f。
   本驱动假设传感器板轴与车体轴对齐；如果板子旋转了 90 度，需要使用
   其他轴映射。车体坐标约定：X 向前，Y 向左，Z 向上。 */
#define ATTITUDE_AXIS_X_SIGN             1.0f
#define ATTITUDE_AXIS_Y_SIGN             1.0f
#define ATTITUDE_AXIS_Z_SIGN             1.0f

/* 姿态模块当前信息。ready 表示初始化和校准成功，之后可以持续调用
   Attitude_Update()；status 表示最近一次初始化或更新的结果。 */
typedef struct
{
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    HAL_StatusTypeDef status;
    uint8_t ready;
} Attitude_Info_t;

/* 初始化 MPU-6500，复位四元数，并可选地校准陀螺仪。
   校准期间小车必须保持静止。 */
HAL_StatusTypeDef Attitude_Init(void);

/* 读取传感器并让滤波器前进 dt_s 秒。建议按固定周期调用
   （示例应用使用 10 ms）。返回传感器状态；失败时保持上一帧姿态不变。 */
HAL_StatusTypeDef Attitude_Update(float dt_s);

/* 将姿态复位为单位四元数，同时保留已校准的陀螺仪零偏。 */
void Attitude_Reset(void);

/* 返回欧拉角，单位为度。指针可以为 NULL。
   横滚/俯仰由重力修正；偏航仅由陀螺仪积分。 */
void Attitude_GetEulerDeg(float *roll_deg, float *pitch_deg, float *yaw_deg);

/* 读取姿态信息结构体。info 为 NULL 时不做任何操作。 */
void Attitude_GetInfo(Attitude_Info_t *info);

#ifdef __cplusplus
}
#endif

#endif /* ATTITUDE_H */
