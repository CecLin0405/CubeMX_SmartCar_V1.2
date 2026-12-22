/**
  ******************************************************************************
  * @file    odometry.c
  * @brief   基于轮式编码器的里程计算：左右轮位移与路径里程。
  ******************************************************************************
  */
#include "odometry.h"
#include <stddef.h>

/* 当前里程结果，以及计算时要用到的起点和上一次中心位移 */
static Odometry_Data_t s_odometry;
static int32_t s_start_total_left;
static int32_t s_start_total_right;
static float s_last_center_m;

/* 取绝对值，累计路径长度用 */
static float Odometry_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

/* 初始化就是重置一次 */
void Odometry_Init(void)
{
    Odometry_Reset();
}

void Odometry_Reset(void)
{
    const Encoder_Info_t *left = Encoder_GetInfo(ENCODER_LEFT);
    const Encoder_Info_t *right = Encoder_GetInfo(ENCODER_RIGHT);

    /* 记下当前累计计数，后面的位移都相对这个起点算 */
    s_start_total_left = (left != NULL) ? left->total_counts : 0;
    s_start_total_right = (right != NULL) ? right->total_counts : 0;

    /* 距离和里程全部清零 */
    s_odometry.left_distance_m = 0.0f;
    s_odometry.right_distance_m = 0.0f;
    s_odometry.center_distance_m = 0.0f;
    s_odometry.total_mileage_m = 0.0f;
    s_last_center_m = 0.0f;
}

void Odometry_Update(void)
{
    const Encoder_Info_t *left = Encoder_GetInfo(ENCODER_LEFT);
    const Encoder_Info_t *right = Encoder_GetInfo(ENCODER_RIGHT);
    float center_m;
    float center_delta_m;

    /* 编码器数据拿不到就直接返回 */
    if ((left == NULL) || (right == NULL))
    {
        return;
    }

    /* 用计数差换算成左右轮各自走过的米数 */
    s_odometry.left_distance_m =
        (float)(left->total_counts - s_start_total_left) /
        ODOMETRY_COUNTS_PER_METER;
    s_odometry.right_distance_m =
        (float)(right->total_counts - s_start_total_right) /
        ODOMETRY_COUNTS_PER_METER;

    /* 车中心位移 = 左右轮位移的平均值 */
    center_m = (s_odometry.left_distance_m + s_odometry.right_distance_m) *
               ODOMETRY_HALF;
    s_odometry.center_distance_m = center_m;

    /* 只要中心在动，就把位移的绝对值累加到里程里 */
    center_delta_m = center_m - s_last_center_m;
    s_odometry.total_mileage_m += Odometry_Abs(center_delta_m);
    s_last_center_m = center_m;
}

/* 复制一份里程数据给 g_car */
void Odometry_Get(Odometry_Data_t *data)
{
    if (data != NULL)
    {
        *data = s_odometry;
    }
}

/* 单项查询接口 */
float Odometry_GetLeftDistanceM(void)
{
    return s_odometry.left_distance_m;
}

float Odometry_GetRightDistanceM(void)
{
    return s_odometry.right_distance_m;
}

float Odometry_GetCenterDistanceM(void)
{
    return s_odometry.center_distance_m;
}

float Odometry_GetTotalMileageM(void)
{
    return s_odometry.total_mileage_m;
}
