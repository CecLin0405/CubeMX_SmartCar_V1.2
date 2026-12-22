/**
  ******************************************************************************
  * @file    ir_sensor.h
  * @brief   五路红外循迹传感器驱动与线位置解析。
  *
  *  bit0 = IR1（最左），bit1 = IR2，bit2 = IR3，bit3 = IR4，
  *  bit4 = IR5（最右）。原始掩码中某位为 1，表示对应传感器输出处于
  *  有效电平。
  ******************************************************************************
  */
#ifndef IR_SENSOR_H
#define IR_SENSOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 1：检测到黑线时传感器输出低电平（当前硬件）。
   0：检测到黑线时传感器输出高电平。 */
#define IR_SENSOR_ACTIVE_LOW             1U

/* 原始通道掩码，从左到右。 */
#define IR_RAW_IR1                       0x01U
#define IR_RAW_IR2                       0x02U
#define IR_RAW_IR3                       0x04U
#define IR_RAW_IR4                       0x08U
#define IR_RAW_IR5                       0x10U
#define IR_RAW_LEFT                      IR_RAW_IR1
#define IR_RAW_CENTER                    IR_RAW_IR3
#define IR_RAW_RIGHT                     IR_RAW_IR5
#define IR_RAW_ALL                       0x1FU

/* 加权平均解析使用的传感器权重。负值表示左侧。
   可按五个传感器的实际间距修改这些值；只有权重之间的比例有意义，
   数值大小决定输出位置的量纲。 */
#define IR_WEIGHT_IR1                    (-2000)
#define IR_WEIGHT_IR2                    (-1000)
#define IR_WEIGHT_IR3                    (0)
#define IR_WEIGHT_IR4                    (1000)
#define IR_WEIGHT_IR5                    (2000)

/* 位置符号约定：负值表示黑线在车体中心左侧。 */
typedef enum
{
    IR_LINE_STATE_LOST = 0,  /* 五路均未检测到：看不到黑线。                    */
    IR_LINE_STATE_LEFT,      /* 加权线位置在中心左侧。                          */
    IR_LINE_STATE_CENTER,    /* 加权线位置在中心。                              */
    IR_LINE_STATE_RIGHT,     /* 加权线位置在中心右侧。                          */
    IR_LINE_STATE_ALL_LOW    /* 五路全有效：全黑或全部超出检测距离。            */
} IR_LineState_t;

typedef struct
{
    uint8_t raw_mask;        /* 从 GPIO 读取的有效电平位掩码。                  */
    IR_LineState_t state;    /* 解析后的线状态。                                */
    int16_t position;        /* 加权位置，负值为左侧。                          */
    uint8_t valid;           /* 仅 LEFT/CENTER/RIGHT 时为 1。                   */
} IR_LineInfo_t;

/* 读取五路 GPIO，返回有效电平掩码。
   当前硬件在输出低电平时返回 1；低电平可能表示黑线，也可能表示
   超出检测距离。 */
uint8_t IR_ReadRaw(void);

/* 解析原始掩码，position 可以为 NULL。返回解析后的状态；
   position 设为有效传感器的加权平均值，LOST 和 ALL_LOW 时为 0。 */
IR_LineState_t IR_Parse(uint8_t raw_mask, int16_t *position);

/* 一次完成读取和解析。info 非空时写满整个结构体。 */
void IR_ReadAndParse(IR_LineInfo_t *info);

/* 供串口调试使用的状态名，返回的字符串不会为 NULL。 */
const char *IR_StateName(IR_LineState_t state);

#ifdef __cplusplus
}
#endif

#endif /* IR_SENSOR_H */
