/**
  ******************************************************************************
  * @file    mpu6500.h
  * @brief   MPU-6500 寄存器级驱动，挂载在 I2C2 上（地址 0x68）。
  *
  *  本驱动只负责读取传感器原始数据和配置器件。单位换算、安装轴符号、
  *  零偏校准和姿态解算放在 attitude.c 中，便于独立修改。
  ******************************************************************************
  */
#ifndef MPU6500_H
#define MPU6500_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "i2c.h"

#define MPU6500_I2C_HANDLE               (&hi2c2)
#define MPU6500_I2C_ADDRESS              0x68U  /* 7 位地址（AD0 接地）。      */
#define MPU6500_I2C_DEVICE_ADDRESS       ((uint16_t)(MPU6500_I2C_ADDRESS << 1U))
#define MPU6500_I2C_TIMEOUT_MS           100U

#define MPU6500_WHO_AM_I_EXPECTED        0x70U

/* 寄存器映射（仅列出本驱动使用的寄存器）。 */
#define MPU6500_REG_SMPLRT_DIV           0x19U
#define MPU6500_REG_CONFIG               0x1AU
#define MPU6500_REG_GYRO_CONFIG          0x1BU
#define MPU6500_REG_ACCEL_CONFIG         0x1CU
#define MPU6500_REG_ACCEL_CONFIG2        0x1DU
#define MPU6500_REG_ACCEL_XOUT_H         0x3BU
#define MPU6500_REG_GYRO_XOUT_H          0x43U
#define MPU6500_REG_PWR_MGMT_1           0x6BU
#define MPU6500_REG_PWR_MGMT_2           0x6CU
#define MPU6500_REG_WHO_AM_I             0x75U

#define MPU6500_RAW_DATA_LENGTH          14U
#define MPU6500_GYRO_DATA_LENGTH         6U

/* PWR_MGMT_1 寄存器字段。 */
#define MPU6500_PWR_MGMT_1_RESET         0x80U
#define MPU6500_PWR_MGMT_1_CLOCK_PLL_XGYRO 0x01U
#define MPU6500_PWR_MGMT_2_ALL_ON        0x00U

/* 采样率 = 陀螺仪输出速率 / (1 + SMPLRT_DIV)。
   开启 DLPF 后陀螺仪输出速率为 1 kHz；DIV=9 对应 100 Hz。 */
#define MPU6500_SMPLRT_DIV_VALUE         9U
#define MPU6500_DLPF_CFG                 3U
#define MPU6500_ACCEL_DLPF_CFG           3U

/* 满量程字段值。修改 FS_SEL 时，必须同时修改对应的灵敏度宏，
   否则陀螺仪/加速度计数值会被错误缩放。
     GYRO_FS_SEL ：0=±250 dps，1=±500，2=±1000，3=±2000
     ACCEL_FS_SEL：0=±2 g，   1=±4 g， 2=±8 g，   3=±16 g */
#define MPU6500_FS_SEL_MASK              0x03U
#define MPU6500_FS_SEL_SHIFT             3U
#define MPU6500_GYRO_FS_SEL              1U
#define MPU6500_ACCEL_FS_SEL             1U

#define MPU6500_GYRO_LSB_PER_DPS         65.5f
#define MPU6500_ACCEL_LSB_PER_G          8192.0f

/* 初始化延时。MPU-6500 上电和复位后都需要等待时间。 */
#define MPU6500_POWER_UP_DELAY_MS        100U
#define MPU6500_RESET_DELAY_MS           100U
#define MPU6500_WAKE_DELAY_MS            10U

typedef struct
{
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temperature;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} MPU6500_Raw_t;

/* 检查 WHO_AM_I、复位、唤醒并配置传感器。器件不存在或 WHO_AM_I
   不符合预期时返回 HAL_ERROR。 */
HAL_StatusTypeDef MPU6500_Init(void);

/* 读取 WHO_AM_I；期望值为 MPU6500_WHO_AM_I_EXPECTED。 */
HAL_StatusTypeDef MPU6500_ReadWhoAmI(uint8_t *who_am_i);

/* 连续读取加速度计、温度和陀螺仪的原始值。 */
HAL_StatusTypeDef MPU6500_ReadRaw(MPU6500_Raw_t *raw);

/* 只连续读取三轴有符号陀螺仪原始计数。 */
HAL_StatusTypeDef MPU6500_ReadGyroRaw(int16_t *x, int16_t *y, int16_t *z);

#ifdef __cplusplus
}
#endif

#endif /* MPU6500_H */
