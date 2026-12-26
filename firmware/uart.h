#ifndef __UART_H
#define __UART_H

#include"basic_function.h"

// ====== 串口 UART(引脚标注：P1.6/P1.7) =======
void UART_Init(void);    //波特率：9600
void UART_Send_BytesData(const char *str, uint16_t len);     //串口发送数据

#endif
