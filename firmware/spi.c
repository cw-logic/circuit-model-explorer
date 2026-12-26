#include"spi.h"

// ====== SPI引脚标注P4.4/P4.5/P4.6/P4.7) ======
// == CS   -- P4.4
// == SCLK -- P4.5
// == SIMO -- P4.6
// == SOMI -- P4.7
// == LDAC -- MCP4922 -- P4.7

// SPI初始化
void SPI_Init(void)
{
    // Configure UCB1 for SPI
    UCB1CTLW0 = UCSWRST; // Put UCA1 in reset state

    UCB1CTLW0 |= UCSSEL__SMCLK    // SMCLK source
               | UCMST            // Master mode
               | UCSYNC           // Synchronous mode (SPI)
               | UCMODE_0         // 3-pin SPI mode
               | UCCKPL_0           // Clock polarity: inactive low (SCLK low when idle)
               | UCCKPH_0           // Clock phase: data captured on rising edge, changed on falling (CPHA=0)
               | UCMSB            // MSB first
               | UC7BIT__8BIT;    // 8-bit word length

    UCB1BRW = 2; // Baud rate control register, divide clock source by UCBRW value

    // Configure pins for UCA1 (Example: P4.5=SCLK, P4.6=SIMO)
    // CRITICAL: Verify these pins exist and function as UCA1CLK and UCA1SIMO on your specific MSP430FR2355 package!
    P4SEL0 |= BIT5 | BIT6 ; // Select UCA1 function for P4.5 (SCLK) and P4.6 (SIMO)andP4.7(SOMI)
    P4SEL1 &= ~(BIT5 | BIT6);

    // Configure CS pin as output and set high initially
    P4DIR|=BIT4;   // CS pin as output+LDAC
    P4OUT|=BIT4;   // CS initially high (deasserted)+LDAC

    UCB1CTLW0 &= ~UCSWRST; // Release UCA1 state machine from reset
}

// 底层原语:交换 1 字节(一切的基础)
uint8_t SPI_Transfer(uint8_t data)
{
    while (!(UCB1IFG & UCTXIFG));   // 等 TXBUF 空
    UCB1TXBUF = data;               // 写入即启动 8 个时钟
    while (!(UCB1IFG & UCRXIFG));   // 等 8 位交换完成
    return UCB1RXBUF;               // 读回换到的字节(自动清 RXIFG)
}

// 发送 len 字节:换回来的字节全部丢弃
void SPI_WriteData(const uint8_t *pData, uint16_t len)
{
    SPI_CS_LOW();                   // 整个事务期间 CS 必须保持低!
    while (len--)
    {
        SPI_Transfer(*pData++);     // 返回值不接 = 丢弃
    }
    while (UCB1STATW & UCBUSY);     // 确认线上传输真正结束
    SPI_CS_HIGH();
}

// 接收 len 字节:发 dummy 去"换",换回来的存进数组
void SPI_ReadData(uint8_t *pData, uint16_t len)
{
    SPI_CS_LOW();                   // 整个事务期间 CS 必须保持低!
    while (len--)
    {
        *pData++ = SPI_Transfer(SPI_DUMMY);
    }
    while (UCB1STATW & UCBUSY);     // 确认线上传输真正结束
    SPI_CS_HIGH();
}

// 最实用的组合:一次完整事务 = 先发命令,再读回应
void SPI_WriteThenRead(const uint8_t *pTx, uint16_t txLen,
                       uint8_t *pRx, uint16_t rxLen)
{
    SPI_WriteData(pTx, txLen);      // 阶段1:发命令/地址(回的字节丢弃)
    SPI_ReadData(pRx, rxLen);       // 阶段2:发 dummy 换有效数据
    while (UCB1STATW & UCBUSY);     // 确认线上传输真正结束
}

// === 外设 -- TLC5615
void TLC5615_Write(uint16_t v)
{
    if (v > 1023) v = 1023;               // 饱和限幅

    uint16_t frame = (uint16_t)(v << 2);  // 4位填充0 + 10位数据 + 2个0
    uint8_t buf[2];
    buf[0] = (uint8_t)(frame >> 8);       // 高字节先发(MSB first)
    buf[1] = (uint8_t)(frame & 0xFF);

    SPI_WriteData(buf, 2);               
}

// === 外设 --MCP4922
// channel: 0=DACA, 1=DACB; value: 0~4095
void MCP4922_Write(unsigned char channel, unsigned int value)
{
    // 配置位: BUF=0(无缓冲), GA=1(1x), SHDN=1(工作)
    unsigned int cmd = 0x3000 | (value & 0x0FFF);
    if (channel) cmd |= 0x8000;          // A/B 位

    SPI_CS_LOW();
    UCB1TXBUF = cmd >> 8;                // 高字节
    while (!(UCB1IFG & UCTXIFG));
    UCB1TXBUF = cmd & 0xFF;              // 低字节
    while (UCB1STATW & UCBUSY);          // 等16位全部移出
    SPI_CS_HIGH();                           // 上升沿锁存进输入寄存器
}

void MCP4922_Update(void)                // 同步更新两路输出
{
    MCP4922_LDAC_LOW();
    __delay_cycles(4);                   // ≥100ns @16MHz
    MCP4922_LDAC_HIGH();
}
// 示例
// int main(void)
// {
//     WDTCTL = WDTPW | WDTHOLD;
//     PM5CTL0 &= ~LOCKLPM5;                // FR系列必须解锁IO
//     SPI_init();

//     MCP4922_write(0, 2048);              // A通道输出 VREF/2
//     MCP4922_write(1, 1024);              // B通道输出 VREF/4
//     MCP4922_update();                    // 两路同时生效

//     while (1) { }
// }

