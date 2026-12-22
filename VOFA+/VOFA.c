#include "VOFA.h"
#define NUM_Date 32
float VOFA_JustFloat_Buffer[NUM_Date];
uint8_t VOFA_JustFloat_Buffer_End = 0;

void VOFA_Rx_CallBack(uint8_t *VOFA_RxDataBuff, uint16_t length)
{
    //搜寻符号位
    uint8_t i = 0;
    uint8_t P_Symbol;
    uint8_t P_Point;
    while(i < length)
    {
        if(VOFA_RxDataBuff[i] == '+' || VOFA_RxDataBuff[i] == '-' ) 
            P_Symbol = i;
        if(VOFA_RxDataBuff[i] == '.') 
            P_Point = i;
        i++;
    }
    
    //取数值
    float VOFA_RX_Float = 0;
    
    i = P_Symbol + 1;
    while(VOFA_RxDataBuff[i] != 0)
    {
        if(i < P_Point)
        {
            VOFA_RX_Float += (VOFA_RxDataBuff[i] - '0') * powf(10, P_Point - i - 1);
        }
        else if(i > P_Point)
        {
            VOFA_RX_Float += (VOFA_RxDataBuff[i] - '0') * powf(10, P_Point - i);
        }
            
        i++;
    }
    //取符号
    if(VOFA_RxDataBuff[P_Symbol] == '-') VOFA_RX_Float = -VOFA_RX_Float;
        
    //根据变量名幅值
//    if     (memcmp(VOFA_RxDataBuff, "1KP", 3) == 0) Angle_PID.Kp = VOFA_RX_Float;
}

//NUM:0~(NUM_Date-1)
void VOFA_JustFloat_AddValue(uint8_t NUM, float Data)
{
    VOFA_JustFloat_Buffer[NUM] = Data;
    VOFA_JustFloat_Buffer_End = MAX(VOFA_JustFloat_Buffer_End, NUM);
}

void VOFA_JustFloat_Send(UART_HandleTypeDef *huart)
{
    uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7f};
    memcpy(&VOFA_JustFloat_Buffer[VOFA_JustFloat_Buffer_End + 1], tail, 4);
    
    HAL_UART_Transmit_DMA(huart, (uint8_t *)VOFA_JustFloat_Buffer, 4*(VOFA_JustFloat_Buffer_End + 2));
}