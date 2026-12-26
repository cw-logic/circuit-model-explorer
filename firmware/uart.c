#include"uart.h"

// ====== 串口 UART(引脚标注：P1.6/P1.7) =======
void UART_Init(void)
{
    P1SEL0 |= BIT6 | BIT7;                    // set 2-UART pin as second function
    // Configure UART
    UCA0CTLW0 |= UCSWRST;
    UCA0CTLW0 |= UCSSEL__SMCLK;

    // 波特率配置: SMCLK=24.576MHz, Baud=38400, 使用OS16
    // BR = 24576000 / (38400 * 16) = 40
    UCA0BR0 = 0x28;  // 40 的低字节
    UCA0BR1 = 0x00;  // 40 的高字节
    UCA0MCTLW = 0x0000 | UCOS16; // OS16使能，UCBRF和UCBRS为0

    UCA0CTLW0 &= ~UCSWRST;                    // Initialize eUSCI
    UCA0IE |= UCRXIE;                         // Enable USCI_A0 RX
}
void UART_Send_BytesData(const char *str, uint16_t len)
{
    if (len == 0 || str == NULL) return;

    uint16_t i = 0;
    for (i = 0; i < len; i++) 
    {
        while (!(UCA0IFG & UCTXIFG));
        UCA0TXBUF = str[i];
    }
}
