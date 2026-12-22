/**
  ******************************************************************************
  * @file    app.c
  * @brief   小车应用层调度与串口自检。
  ******************************************************************************
  */
#include "app.h"
#include "main.h"
#include "usart.h"
#include "car.h"
#include <stdio.h>
#include <string.h>

static uint32_t s_last_encoder_ms;           /* 上次编码器读取时间 */
static uint32_t s_last_attitude_ms;          /* 上次姿态解算时间 */
static uint32_t s_last_telemetry_ms;         /* 上次周期监控时间 */

/* 中断发送状态和静态发送缓冲区。HAL_UART_Transmit_IT() 只保存缓冲区
   指针，发送完成前该缓冲区不能被改写，所以不能直接传局部数组。 */
static volatile uint8_t s_uart_tx_busy; /* 串口空闲标志位，0表示空闲 */
static uint8_t s_uart_tx_buffer[APP_UART_TX_BUFFER_SIZE];

/* 串口仅用于上位机调试，发送自检数据。发送采用中断方式，不阻塞主循环。
   若上一帧尚未发完，本帧直接丢弃，返回 HAL_BUSY。 */
/* 本项目的通用串口发送函数 */   
static HAL_StatusTypeDef App_UartSend(const char *text, uint16_t length)
{
    HAL_StatusTypeDef status;

    /*逻辑懂得都懂*/
    if ((text == NULL) || (length == 0U) ||
        (length > (uint16_t)APP_UART_TX_BUFFER_SIZE))
    {
        return HAL_ERROR;
    }

    if (s_uart_tx_busy != 0U)
    {
        return HAL_BUSY;
    }

    /* memcpy 把内容复制进入 s_uart_tx_buffer */
    memcpy(s_uart_tx_buffer, text, (size_t)length);
    s_uart_tx_busy = 1U;

    status = HAL_UART_Transmit_IT(&huart1, (uint8_t *)s_uart_tx_buffer, length);
    
    /* 没发出去不要了 */
    if (status != HAL_OK)
    {
        s_uart_tx_busy = 0U;
    }

    return status;
}

static long App_ScalePrint(float value)
{
    return (long)(value * APP_PRINT_SCALE);
}

/*硬件资源的状态，*/
/*HAL_StatusTypeDef 用于表示硬件抽象层（HAL）函数的返回状态。*/
/*允许用户了解函数调用的结果，从而进行适当的错误处理或后续操作。*/
static void App_SendBootStatus(void)
{
    char message[APP_UART_TX_BUFFER_SIZE];
    int length;

    /* HAL_OK       = 0x00U, 操作成功完成
       HAL_ERROR    = 0x01U, 操作发生错误
       HAL_BUSY     = 0x02U, 操作正在进行中
       HAL_TIMEOUT  = 0x03U  操作超时      */
    length = snprintf(message, sizeof(message),
                      "\r\nSmartCar V1.2 boot\r\n"
                      "init: servo=%d motor=%d encoder=%d mpu_attitude=%d\r\n"
                      "motor output held at 0; demo only reads sensors\r\n",
                      (int)g_car.init_status.servo,
                      (int)g_car.init_status.motor,
                      (int)g_car.init_status.encoder,
                      (int)g_car.init_status.attitude);
    if ((length > 0) && ((size_t)length < sizeof(message)))
    {
        /* 启动中断发送；实际发送在中断中完成 */
        (void)App_UartSend(message, (uint16_t)length);
    }
}

/* 任务调度初始化 */
void App_Init(void)
{
    /* 初始化全部模块并填充 g_car；电机保持停止，舵机回到标定零位。 */
    Car_Init();

    /* 从 g_car.init_status 打印各模块初始化结果。 */
    App_SendBootStatus();

    /* 初始化时间片 */
    s_last_encoder_ms = HAL_GetTick();
    s_last_attitude_ms = s_last_encoder_ms;
    s_last_telemetry_ms = s_last_encoder_ms;
}

/* 重复调度更新外设，重复观察数据，在while（1）循环里 */
void App_Loop(void)
{
    uint32_t now_ms = HAL_GetTick();

    /* 编码器读取计时判断 */
    if ((now_ms - s_last_encoder_ms) >= APP_ENCODER_PERIOD_MS)
    {
        s_last_encoder_ms = now_ms;
        Encoder_Update();  /* 更新电机反馈数据 */
        Odometry_Update(); /* 更新里程 */
    }

    if (g_car.attitude.ready != 0U)
    {
        if ((now_ms - s_last_attitude_ms) >= APP_ATTITUDE_PERIOD_MS)
        {
            uint32_t dt_ms = now_ms - s_last_attitude_ms;

            s_last_attitude_ms = now_ms;
            (void)Attitude_Update((float)dt_ms / APP_MS_PER_SECOND);
        }
    }

    /* 所有模块更新完成后，把当前状态汇总到全局结构体 g_car。 */
    Car_Update();

    /* 遥测计时判断 */
    if ((now_ms - s_last_telemetry_ms) >= APP_TELEMETRY_PERIOD_MS)
    {
        char message[APP_UART_TX_BUFFER_SIZE];
        int length;

        /* 同步遥测时间 */
        s_last_telemetry_ms = now_ms;

        /* 造字符 */
        /* 车所有的信息都在这里了 */
        length = snprintf(message, sizeof(message),
                          "IR=%02X %s pos=%d | "
                          "ENC L d=%ld tot=%ld rev10=%ld rpm10=%ld dir=%d | "
                          "R d=%ld tot=%ld rev10=%ld rpm10=%ld dir=%d | "
                          "ODO c10=%ld m10=%ld | "
                          "ATT r10=%ld p10=%ld y10=%ld st=%d\r\n",
                          (unsigned int)g_car.ir.raw_mask,
                          IR_StateName(g_car.ir.state),
                          (int)g_car.ir.position,
                          (long)g_car.encoder.left.delta_counts,
                          (long)g_car.encoder.left.total_counts,
                          App_ScalePrint(g_car.encoder.left.total_revolutions),
                          App_ScalePrint(g_car.encoder.left.speed_rpm),
                          (int)g_car.encoder.left.direction,
                          (long)g_car.encoder.right.delta_counts,
                          (long)g_car.encoder.right.total_counts,
                          App_ScalePrint(g_car.encoder.right.total_revolutions),
                          App_ScalePrint(g_car.encoder.right.speed_rpm),
                          (int)g_car.encoder.right.direction,
                          App_ScalePrint(g_car.odometry.center_distance_m),
                          App_ScalePrint(g_car.odometry.total_mileage_m),
                          App_ScalePrint(g_car.attitude.roll_deg),
                          App_ScalePrint(g_car.attitude.pitch_deg),
                          App_ScalePrint(g_car.attitude.yaw_deg),
                          (int)g_car.attitude.status);

        if ((length > 0) && ((size_t)length < sizeof(message)))
        {
            (void)App_UartSend(message, (uint16_t)length);
        }

        /* 准备好了，指示灯反转*/
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
}

/* HAL 的串口中断处理完成后调用此回调，释放发送缓冲区。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        s_uart_tx_busy = 0U;
    }
}
