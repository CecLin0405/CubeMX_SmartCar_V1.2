/**
  ******************************************************************************
  * @file    ir_sensor.c
  * @brief   五路红外循迹传感器驱动与线位置解析。
  ******************************************************************************
  */
#include "ir_sensor.h"
#include "main.h"

/* 读一个红外引脚，按有效电平转成 0/1 */
static uint8_t IR_ReadChannel(GPIO_TypeDef *port, uint16_t pin)
{
    /* 当前模块低电平有效；如需改高电平有效，改 IR_SENSOR_ACTIVE_LOW */
#if (IR_SENSOR_ACTIVE_LOW != 0U)
    return (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET) ? 1U : 0U;
#else
    return (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET) ? 1U : 0U;
#endif
}

uint8_t IR_ReadRaw(void)
{
    /* 五路逐个读取，按 bit0..bit4 拼成一个掩码 */
    uint8_t mask = 0U;

    /* 按位或运算 */
    if (IR_ReadChannel(IR1_GPIO_Port, IR1_Pin) != 0U)
    {
        mask |= IR_RAW_LEFT;
    }
    if (IR_ReadChannel(IR2_GPIO_Port, IR2_Pin) != 0U)
    {
        mask |= IR_RAW_IR2;
    }
    if (IR_ReadChannel(IR3_GPIO_Port, IR3_Pin) != 0U)
    {
        mask |= IR_RAW_CENTER;
    }
    if (IR_ReadChannel(IR4_GPIO_Port, IR4_Pin) != 0U)
    {
        mask |= IR_RAW_IR4;
    }
    if (IR_ReadChannel(IR5_GPIO_Port, IR5_Pin) != 0U)
    {
        mask |= IR_RAW_RIGHT;
    }

    return mask;
}

IR_LineState_t IR_Parse(uint8_t raw_mask, int16_t *position)
{
    int32_t weighted_sum = 0;
    int32_t active_count = 0;
    int16_t result = 0;
    IR_LineState_t state;

    /* 只保留低 5 位，防止其他数据干扰 */
    raw_mask &= IR_RAW_ALL;

    if (raw_mask == 0U)
    {
        /* 五路都没信号：看不到线 */
        state = IR_LINE_STATE_LOST;
    }
    else if (raw_mask == IR_RAW_ALL)
    {
        /* 五路同时有效可能是真的全黑表面，也可能是所有传感器都超出
           检测距离。硬件无法区分这两种情况，因此解析器不会把它当作
           有效的线位置。 */
        state = IR_LINE_STATE_ALL_LOW;
    }
    else
    {
        /* 把有效传感器的权重加起来，同时统计有效路数 */
        if ((raw_mask & IR_RAW_IR1) != 0U)
        {
            weighted_sum += IR_WEIGHT_IR1;
            active_count++;
        }
        if ((raw_mask & IR_RAW_IR2) != 0U)
        {
            weighted_sum += IR_WEIGHT_IR2;
            active_count++;
        }
        if ((raw_mask & IR_RAW_IR3) != 0U)
        {
            weighted_sum += IR_WEIGHT_IR3;
            active_count++;
        }
        if ((raw_mask & IR_RAW_IR4) != 0U)
        {
            weighted_sum += IR_WEIGHT_IR4;
            active_count++;
        }
        if ((raw_mask & IR_RAW_IR5) != 0U)
        {
            weighted_sum += IR_WEIGHT_IR5;
            active_count++;
        }

        if (active_count == 0)
        {
            state = IR_LINE_STATE_LOST;
        }
        else
        {
            /* 权重和除以有效路数，得到平均位置 */
            result = (int16_t)(weighted_sum / active_count);
            /* 负值在左，正值在右，0 在中间 */
            if (result < 0)
            {
                state = IR_LINE_STATE_LEFT;
            }
            else if (result > 0)
            {
                state = IR_LINE_STATE_RIGHT;
            }
            else
            {
                state = IR_LINE_STATE_CENTER;
            }
        }
    }

    /* 调用者需要位置时才写回 */
    if (position != NULL)
    {
        *position = result;
    }

    return state;
}

void IR_ReadAndParse(IR_LineInfo_t *info)
{
    uint8_t raw_mask;
    IR_LineState_t state;
    int16_t position = 0;

    /* 空指针直接返回，避免访问非法地址 */
    if (info == NULL)
    {
        return;
    }

    /* 先读原始掩码，再解析成状态和位置 */
    raw_mask = IR_ReadRaw();
    state = IR_Parse(raw_mask, &position);

    /* 把结果填进结构体 */
    info->raw_mask = raw_mask;
    info->state = state;
    info->position = position;
    /* 只有左/中/右才算有效位置，丢线和全低都不算 */
    info->valid = ((state == IR_LINE_STATE_LEFT) ||
                   (state == IR_LINE_STATE_CENTER) ||
                   (state == IR_LINE_STATE_RIGHT)) ? 1U : 0U;
}

/* 把状态转成串口打印用的字符串 */
const char *IR_StateName(IR_LineState_t state)
{
    switch (state)
    {
        case IR_LINE_STATE_LEFT:
            return "LEFT";
        case IR_LINE_STATE_CENTER:
            return "CENTER";
        case IR_LINE_STATE_RIGHT:
            return "RIGHT";
        case IR_LINE_STATE_ALL_LOW:
            return "ALL_LOW";
        case IR_LINE_STATE_LOST:
        default:
            return "LOST";
    }
}
