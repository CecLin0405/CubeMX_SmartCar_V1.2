/**
  ******************************************************************************
  * @file    attitude.c
  * @brief   基于 MPU-6500 的六轴 Mahony 互补滤波姿态解算。
  *
  *  使用配置的满量程灵敏度，把传感器坐标转换为 rad/s 和 g。
  *  ATTITUDE_AXIS_*_SIGN 可以翻转某个轴。四元数初始化为单位四元数，
  *  小车静止时会逐渐收敛到重力方向。
  ******************************************************************************
  */
#include "attitude.h"
#include <math.h>
#include <stddef.h>

/* 当前姿态四元数：w、x、y、z */
static float s_quaternion[4];          /* w、x、y、z */
/* Mahony 积分误差：x、y、z */
static float s_integral_error[3];      /* x、y、z */
/* 启动校准时测得的陀螺仪零偏，单位度/秒 */
static float s_gyro_bias_dps[3];
/* 解算得到的欧拉角 */
static float s_roll_deg;
static float s_pitch_deg;
static float s_yaw_deg;
/* 模块状态：status 是最近一次结果，ready 表示初始化成功 */
static HAL_StatusTypeDef s_attitude_status = HAL_ERROR;
static uint8_t s_attitude_ready;

/* 数值限幅 */
static float Attitude_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

#if (ATTITUDE_CALIBRATE_GYRO != 0U)
/* 上电时连续采样静止的陀螺仪，求平均零偏 */
static HAL_StatusTypeDef Attitude_CalibrateGyro(void)
{
    int32_t gyro_sum_x = 0;
    int32_t gyro_sum_y = 0;
    int32_t gyro_sum_z = 0;
    uint32_t sample_count = 0U;
    uint32_t i;

    /* 多采几次取平均，减小单次噪声 */
    for (i = 0U; i < (uint32_t)ATTITUDE_GYRO_CALIB_SAMPLES; i++)
    {
        int16_t gx;
        int16_t gy;
        int16_t gz;

        /* 只累加读取成功的样本 */
        if (MPU6500_ReadGyroRaw(&gx, &gy, &gz) == HAL_OK)
        {
            gyro_sum_x += (int32_t)gx;
            gyro_sum_y += (int32_t)gy;
            gyro_sum_z += (int32_t)gz;
            sample_count++;
        }

        HAL_Delay(ATTITUDE_GYRO_CALIB_DELAY_MS);
    }

    /* 一次都没读到，校准失败 */
    if (sample_count == 0U)
    {
        return HAL_ERROR;
    }

    /* 平均值从原始计数换算成度/秒，作为零偏 */
    s_gyro_bias_dps[0] = ((float)gyro_sum_x / (float)sample_count) /
                         MPU6500_GYRO_LSB_PER_DPS;
    s_gyro_bias_dps[1] = ((float)gyro_sum_y / (float)sample_count) /
                         MPU6500_GYRO_LSB_PER_DPS;
    s_gyro_bias_dps[2] = ((float)gyro_sum_z / (float)sample_count) /
                         MPU6500_GYRO_LSB_PER_DPS;

    return HAL_OK;
}
#endif

/* 把四元数转成欧拉角，单位度 */
static void Attitude_UpdateEuler(void)
{
    float w = s_quaternion[0];
    float x = s_quaternion[1];
    float y = s_quaternion[2];
    float z = s_quaternion[3];
    float sin_pitch;

    /* 标准的四元数转 ZYX 欧拉角公式。atan2f 可处理完整范围，
       asinf 的输入则需要钳位到有效定义域。 */
    s_roll_deg = atan2f(2.0f * (w * x + y * z),
                        1.0f - 2.0f * (x * x + y * y)) * ATTITUDE_RAD_TO_DEG;

    sin_pitch = 2.0f * (w * y - z * x);
    sin_pitch = Attitude_Clamp(sin_pitch,
                               -ATTITUDE_UNIT_LIMIT,
                               ATTITUDE_UNIT_LIMIT);
    s_pitch_deg = asinf(sin_pitch) * ATTITUDE_RAD_TO_DEG;

    s_yaw_deg = atan2f(2.0f * (w * z + x * y),
                       1.0f - 2.0f * (y * y + z * z)) * ATTITUDE_RAD_TO_DEG;
}

/* 初始化 MPU 和姿态；任何一步失败都不标记 ready */
HAL_StatusTypeDef Attitude_Init(void)
{
    HAL_StatusTypeDef status;

    /* 先把状态置为未就绪 */
    s_attitude_ready = 0U;
    s_attitude_status = HAL_ERROR;

    /* 清空零偏 */
    s_gyro_bias_dps[0] = 0.0f;
    s_gyro_bias_dps[1] = 0.0f;
    s_gyro_bias_dps[2] = 0.0f;

    /* 先让 MPU 正常工作 */
    status = MPU6500_Init();
    if (status != HAL_OK)
    {
        s_attitude_status = status;
        return status;
    }

    /* 姿态回到水平 */
    Attitude_Reset();

    /* 需要的话再做零偏校准，此时小车必须静止 */
#if (ATTITUDE_CALIBRATE_GYRO != 0U)
    status = Attitude_CalibrateGyro();
    if (status != HAL_OK)
    {
        s_attitude_status = status;
        return status;
    }
#endif

    /* 全部成功，标记可以被主循环使用 */
    s_attitude_status = HAL_OK;
    s_attitude_ready = 1U;
    return HAL_OK;
}

/* 读取一次 IMU，更新姿态 */
HAL_StatusTypeDef Attitude_Update(float dt_s)
{
    HAL_StatusTypeDef status;
    MPU6500_Raw_t raw;
    float gx;
    float gy;
    float gz;
    float ax = 0.0f;
    float ay = 0.0f;
    float az = 0.0f;
    float w;
    float x;
    float y;
    float z;
    float half_dt;
    float norm;

    /* 没初始化成功就不能解算 */
    if (s_attitude_ready == 0U)
    {
        s_attitude_status = HAL_ERROR;
        return HAL_ERROR;
    }
    /* 时间步长必须为正，否则积分没意义 */
    if (dt_s <= 0.0f)
    {
        s_attitude_status = HAL_ERROR;
        return HAL_ERROR;
    }
    /* 时间太长就限幅，防止卡顿后一次积分跳太多 */
    if (dt_s > ATTITUDE_MAX_DT_S)
    {
        dt_s = ATTITUDE_MAX_DT_S;
    }

    /* 读取加速度计和陀螺仪原始数据 */
    status = MPU6500_ReadRaw(&raw);
    if (status != HAL_OK)
    {
        s_attitude_status = status;
        return status;
    }

    /* 先在传感器坐标系中减去校准零偏，再应用安装方向符号，
       最后把陀螺仪角速度从度/秒转换为弧度/秒。 */
    gx = (((float)raw.gyro_x / MPU6500_GYRO_LSB_PER_DPS) -
          s_gyro_bias_dps[0]) * ATTITUDE_AXIS_X_SIGN * ATTITUDE_DEG_TO_RAD;
    gy = (((float)raw.gyro_y / MPU6500_GYRO_LSB_PER_DPS) -
          s_gyro_bias_dps[1]) * ATTITUDE_AXIS_Y_SIGN * ATTITUDE_DEG_TO_RAD;
    gz = (((float)raw.gyro_z / MPU6500_GYRO_LSB_PER_DPS) -
          s_gyro_bias_dps[2]) * ATTITUDE_AXIS_Z_SIGN * ATTITUDE_DEG_TO_RAD;

#if (ATTITUDE_USE_ACCEL != 0U)
    /* 加速度计换算成 g，并按安装方向调整符号 */
    ax = ((float)raw.accel_x / MPU6500_ACCEL_LSB_PER_G) * ATTITUDE_AXIS_X_SIGN;
    ay = ((float)raw.accel_y / MPU6500_ACCEL_LSB_PER_G) * ATTITUDE_AXIS_Y_SIGN;
    az = ((float)raw.accel_z / MPU6500_ACCEL_LSB_PER_G) * ATTITUDE_AXIS_Z_SIGN;

    /* 加速度模长接近 1g 时才拿来修正倾角 */
    norm = sqrtf(ax * ax + ay * ay + az * az);
    if ((norm >= ATTITUDE_ACCEL_MIN_G) && (norm <= ATTITUDE_ACCEL_MAX_G))
    {
        float inv_norm = 1.0f / norm;
        float vx;
        float vy;
        float vz;
        float ex;
        float ey;
        float ez;

        /* 归一化，只保留方向 */
        ax *= inv_norm;
        ay *= inv_norm;
        az *= inv_norm;

        /* 由当前四元数估计的重力方向，表示在车体坐标系中。 */
        vx = 2.0f * (s_quaternion[1] * s_quaternion[3] -
                     s_quaternion[0] * s_quaternion[2]);
        vy = 2.0f * (s_quaternion[0] * s_quaternion[1] +
                     s_quaternion[2] * s_quaternion[3]);
        vz = s_quaternion[0] * s_quaternion[0] -
             s_quaternion[1] * s_quaternion[1] -
             s_quaternion[2] * s_quaternion[2] +
             s_quaternion[3] * s_quaternion[3];

        /* 实测重力方向与估计重力方向的叉乘误差。 */
        ex = (ay * vz) - (az * vy);
        ey = (az * vx) - (ax * vz);
        ez = (ax * vy) - (ay * vx);

        /* 误差反馈到角速度：Kp 立即修正，Ki 慢慢积分修正 */
        if (ATTITUDE_MAHONY_KI > 0.0f)
        {
            s_integral_error[0] += ATTITUDE_MAHONY_KI * ex * dt_s;
            s_integral_error[1] += ATTITUDE_MAHONY_KI * ey * dt_s;
            s_integral_error[2] += ATTITUDE_MAHONY_KI * ez * dt_s;
        }

        gx += ATTITUDE_MAHONY_KP * ex + s_integral_error[0];
        gy += ATTITUDE_MAHONY_KP * ey + s_integral_error[1];
        gz += ATTITUDE_MAHONY_KP * ez + s_integral_error[2];
    }
#endif

    /* 按 q_dot = 0.5 * q (x) [0, gyro] 积分四元数。
       所有分量都必须使用积分前的旧四元数计算。 */
    w = s_quaternion[0];
    x = s_quaternion[1];
    y = s_quaternion[2];
    z = s_quaternion[3];
    half_dt = 0.5f * dt_s;

    s_quaternion[0] = w + (-x * gx - y * gy - z * gz) * half_dt;
    s_quaternion[1] = x + (w * gx + y * gz - z * gy) * half_dt;
    s_quaternion[2] = y + (w * gy - x * gz + z * gx) * half_dt;
    s_quaternion[3] = z + (w * gz + x * gy - y * gx) * half_dt;

    /* 积分后的四元数长度会漂，重新归一化 */
    norm = sqrtf((s_quaternion[0] * s_quaternion[0]) +
                 (s_quaternion[1] * s_quaternion[1]) +
                 (s_quaternion[2] * s_quaternion[2]) +
                 (s_quaternion[3] * s_quaternion[3]));
    if (norm > 0.0f)
    {
        s_quaternion[0] /= norm;
        s_quaternion[1] /= norm;
        s_quaternion[2] /= norm;
        s_quaternion[3] /= norm;
    }

    /* 更新欧拉角，标记本次成功 */
    Attitude_UpdateEuler();
    s_attitude_status = HAL_OK;
    return HAL_OK;
}

/* 姿态回到水平，积分误差和角度全部清零 */
void Attitude_Reset(void)
{
    s_quaternion[0] = 1.0f;
    s_quaternion[1] = 0.0f;
    s_quaternion[2] = 0.0f;
    s_quaternion[3] = 0.0f;
    s_integral_error[0] = 0.0f;
    s_integral_error[1] = 0.0f;
    s_integral_error[2] = 0.0f;
    s_roll_deg = 0.0f;
    s_pitch_deg = 0.0f;
    s_yaw_deg = 0.0f;
}

/* 分别取三个角，传空指针就不写 */
void Attitude_GetEulerDeg(float *roll_deg, float *pitch_deg, float *yaw_deg)
{
    if (roll_deg != NULL)
    {
        *roll_deg = s_roll_deg;
    }
    if (pitch_deg != NULL)
    {
        *pitch_deg = s_pitch_deg;
    }
    if (yaw_deg != NULL)
    {
        *yaw_deg = s_yaw_deg;
    }
}

/* 把姿态和状态打包给 g_car */
void Attitude_GetInfo(Attitude_Info_t *info)
{
    if (info != NULL)
    {
        info->roll_deg = s_roll_deg;
        info->pitch_deg = s_pitch_deg;
        info->yaw_deg = s_yaw_deg;
        info->status = s_attitude_status;
        info->ready = s_attitude_ready;
    }
}
