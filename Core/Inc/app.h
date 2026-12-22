/**
  ******************************************************************************
  * @file    app.h
  * @brief   智能小车应用层调度与串口自检。
  *
  *  main.c 只负责 CubeMX 外设初始化，然后调用 App_Init()/App_Loop()。
  *  自检循环保持电机停止，并周期性输出传感器数据。
  ******************************************************************************
  */
#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C" {
#endif

/* 周期任务调度参数。 */
#define APP_ENCODER_PERIOD_MS            10U   /* 编码器读取计时时间 */
#define APP_ATTITUDE_PERIOD_MS           10U   /* 姿态解算计时时间 */
#define APP_TELEMETRY_PERIOD_MS          500U  /* 遥测计时时间 */

/* 串口自检输出参数。 */
#define APP_UART_TIMEOUT_MS              100U      /* 串口发送超时时间 */
#define APP_UART_TX_BUFFER_SIZE          320U      /* 串口发送信息的长度 */
#define APP_MS_PER_SECOND                1000.0f   /* 毫秒换算成秒，给姿态解算的 dt_s 用 */
#define APP_PRINT_SCALE                  10.0f     /* 把浮点数放大 10 倍，转成整数后再打印 */

/* 初始化全部小车模块。电机保持停止，舵机移动到标定后的零位脉宽。 */
void App_Init(void);

/* 非阻塞协作式调度器，在主循环中持续调用。 */
void App_Loop(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_H */
