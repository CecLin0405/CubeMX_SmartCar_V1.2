/**
  ******************************************************************************
  * @file    mpu6500.c
  * @brief   MPU-6500 寄存器级驱动，挂载在 I2C2 上（地址 0x68）。
  ******************************************************************************
  */
#include "mpu6500.h"
#include <stddef.h>

/* 向指定寄存器写一个字节 */
static HAL_StatusTypeDef MPU6500_WriteRegister(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(MPU6500_I2C_HANDLE,
                             MPU6500_I2C_DEVICE_ADDRESS,
                             (uint16_t)reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &value,
                             1U,
                             MPU6500_I2C_TIMEOUT_MS);
}

/* 从指定寄存器读一个字节 */
static HAL_StatusTypeDef MPU6500_ReadRegister(uint8_t reg, uint8_t *value)
{
    /* 空指针保护 */
    if (value == NULL)
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Read(MPU6500_I2C_HANDLE,
                            MPU6500_I2C_DEVICE_ADDRESS,
                            (uint16_t)reg,
                            I2C_MEMADD_SIZE_8BIT,
                            value,
                            1U,
                            MPU6500_I2C_TIMEOUT_MS);
}

/* 高字节在前，拼成有符号 16 位原始值 */
static int16_t MPU6500_CombineBytes(uint8_t high, uint8_t low)
{
    return (int16_t)(((uint16_t)high << 8U) | (uint16_t)low);
}

/* 读器件 ID，确认 MPU 是否在线 */
HAL_StatusTypeDef MPU6500_ReadWhoAmI(uint8_t *who_am_i)
{
    return MPU6500_ReadRegister(MPU6500_REG_WHO_AM_I, who_am_i);
}

HAL_StatusTypeDef MPU6500_Init(void)
{
    HAL_StatusTypeDef status;
    uint8_t who_am_i = 0U;
    uint8_t gyro_config;
    uint8_t accel_config;

    /* 上电后先等传感器稳定 */
    HAL_Delay(MPU6500_POWER_UP_DELAY_MS);

    /* 先确认 WHO_AM_I，通信失败或者型号不对就不继续 */
    status = MPU6500_ReadWhoAmI(&who_am_i);
    if (status != HAL_OK)
    {
        return status;
    }
    if (who_am_i != MPU6500_WHO_AM_I_EXPECTED)
    {
        return HAL_ERROR;
    }

    /* 软复位，等内部电路稳定 */
    status = MPU6500_WriteRegister(MPU6500_REG_PWR_MGMT_1,
                                   MPU6500_PWR_MGMT_1_RESET);
    if (status != HAL_OK)
    {
        return status;
    }
    HAL_Delay(MPU6500_RESET_DELAY_MS);

    /* 唤醒并选择陀螺仪 PLL 作为时钟 */
    status = MPU6500_WriteRegister(MPU6500_REG_PWR_MGMT_1,
                                   MPU6500_PWR_MGMT_1_CLOCK_PLL_XGYRO);
    if (status != HAL_OK)
    {
        return status;
    }
    HAL_Delay(MPU6500_WAKE_DELAY_MS);

    /* 三轴都上电，并设置采样率和低通滤波 */
    status = MPU6500_WriteRegister(MPU6500_REG_PWR_MGMT_2,
                                   MPU6500_PWR_MGMT_2_ALL_ON);
    if (status != HAL_OK)
    {
        return status;
    }
    status = MPU6500_WriteRegister(MPU6500_REG_SMPLRT_DIV,
                                   MPU6500_SMPLRT_DIV_VALUE);
    if (status != HAL_OK)
    {
        return status;
    }
    status = MPU6500_WriteRegister(MPU6500_REG_CONFIG, MPU6500_DLPF_CFG);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 陀螺仪量程 */
    gyro_config = (uint8_t)(((uint8_t)MPU6500_GYRO_FS_SEL &
                             MPU6500_FS_SEL_MASK) << MPU6500_FS_SEL_SHIFT);
    status = MPU6500_WriteRegister(MPU6500_REG_GYRO_CONFIG, gyro_config);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 加速度计量程 */
    accel_config = (uint8_t)(((uint8_t)MPU6500_ACCEL_FS_SEL &
                              MPU6500_FS_SEL_MASK) << MPU6500_FS_SEL_SHIFT);
    status = MPU6500_WriteRegister(MPU6500_REG_ACCEL_CONFIG, accel_config);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 加速度计低通滤波，最后这次写操作的结果直接返回 */
    status = MPU6500_WriteRegister(MPU6500_REG_ACCEL_CONFIG2,
                                   MPU6500_ACCEL_DLPF_CFG);
    return status;
}

HAL_StatusTypeDef MPU6500_ReadRaw(MPU6500_Raw_t *raw)
{
    HAL_StatusTypeDef status;
    uint8_t buffer[MPU6500_RAW_DATA_LENGTH];

    /* 空指针保护 */
    if (raw == NULL)
    {
        return HAL_ERROR;
    }

    /* 从加速度寄存器开始一次连读 14 字节，避免数据前后不同步 */
    status = HAL_I2C_Mem_Read(MPU6500_I2C_HANDLE,
                              MPU6500_I2C_DEVICE_ADDRESS,
                              (uint16_t)MPU6500_REG_ACCEL_XOUT_H,
                              I2C_MEMADD_SIZE_8BIT,
                              buffer,
                              (uint16_t)sizeof(buffer),
                              MPU6500_I2C_TIMEOUT_MS);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 按顺序拆出三轴加速度、温度和角速度 */
    raw->accel_x = MPU6500_CombineBytes(buffer[0], buffer[1]);
    raw->accel_y = MPU6500_CombineBytes(buffer[2], buffer[3]);
    raw->accel_z = MPU6500_CombineBytes(buffer[4], buffer[5]);
    raw->temperature = MPU6500_CombineBytes(buffer[6], buffer[7]);
    raw->gyro_x = MPU6500_CombineBytes(buffer[8], buffer[9]);
    raw->gyro_y = MPU6500_CombineBytes(buffer[10], buffer[11]);
    raw->gyro_z = MPU6500_CombineBytes(buffer[12], buffer[13]);

    return HAL_OK;
}

HAL_StatusTypeDef MPU6500_ReadGyroRaw(int16_t *x, int16_t *y, int16_t *z)
{
    HAL_StatusTypeDef status;
    uint8_t buffer[MPU6500_GYRO_DATA_LENGTH];

    /* 三个输出指针都要有效 */
    if ((x == NULL) || (y == NULL) || (z == NULL))
    {
        return HAL_ERROR;
    }

    /* 只读 6 字节陀螺仪原始值 */
    status = HAL_I2C_Mem_Read(MPU6500_I2C_HANDLE,
                              MPU6500_I2C_DEVICE_ADDRESS,
                              (uint16_t)MPU6500_REG_GYRO_XOUT_H,
                              I2C_MEMADD_SIZE_8BIT,
                              buffer,
                              (uint16_t)sizeof(buffer),
                              MPU6500_I2C_TIMEOUT_MS);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 拆成三轴原始值 */
    *x = MPU6500_CombineBytes(buffer[0], buffer[1]);
    *y = MPU6500_CombineBytes(buffer[2], buffer[3]);
    *z = MPU6500_CombineBytes(buffer[4], buffer[5]);

    return HAL_OK;
}
