/**
  ******************************************************************************
  * @file    odometry.h
  * @brief   基于轮式编码器的里程计算：左右轮位移与路径里程。
  *
  *  距离均相对最近一次 Odometry_Init()/Odometry_Reset() 调用计算。
  *  total_mileage_m 累加车体中心位移的绝对值，因此原地旋转不会增加
  *  路径里程。
  ******************************************************************************
  */
#ifndef ODOMETRY_H
#define ODOMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "encoder.h"

#define ODOMETRY_WHEEL_DIAMETER_MM       65.0f
#define ODOMETRY_PI                      3.14159265358979323846f
#define ODOMETRY_MM_PER_M                1000.0f
#define ODOMETRY_HALF                    0.5f

#define ODOMETRY_WHEEL_CIRCUMFERENCE_M   \
    (ODOMETRY_PI * ODOMETRY_WHEEL_DIAMETER_MM / ODOMETRY_MM_PER_M)

/* 每米计数，使用与转速计算相同的编码器常量推导。 */
#define ODOMETRY_COUNTS_PER_METER        \
    (ENCODER_COUNTS_PER_OUTPUT_REV / ODOMETRY_WHEEL_CIRCUMFERENCE_M)

typedef struct
{
    float left_distance_m;       /* 左轮有符号位移。                                */
    float right_distance_m;      /* 右轮有符号位移。                                */
    float center_distance_m;     /* 车体中心有符号位移。                            */
    float total_mileage_m;       /* 车体中心累计路径长度。                          */
} Odometry_Data_t;

/* 把当前编码器累计值记录为距离起点并清零里程。
   请在 Encoder_Init() 之后调用。 */
void Odometry_Init(void);

/* 清零距离和里程，并把当前编码器累计值设为新的起点。 */
void Odometry_Reset(void);

/* 根据编码器累计值重新计算位移并累加里程。
   请在 Encoder_Update() 之后调用。 */
void Odometry_Update(void);

void Odometry_Get(Odometry_Data_t *data);
float Odometry_GetLeftDistanceM(void);
float Odometry_GetRightDistanceM(void);
float Odometry_GetCenterDistanceM(void);
float Odometry_GetTotalMileageM(void);

#ifdef __cplusplus
}
#endif

#endif /* ODOMETRY_H */
