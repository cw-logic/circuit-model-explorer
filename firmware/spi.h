#ifndef __SPI_H
#define __SPI_H

#include <msp430.h>
#include <stdint.h>

// ====== SPI引脚标注P4.4/P4.5/P4.6/P4.7) ======
//注意:更换不同的外设需要修改SPI_Init()中的引脚配置
// == CS   -- P4.4
// == SCLK -- P4.5
// == SIMO -- P4.6
// == SOMI -- P4.7
// == LDAC -- MCP4922 -- P4.7

#define SPI_CS_LOW()   (P4OUT &= ~BIT4)
#define SPI_CS_HIGH()  (P4OUT |=  BIT4)
#define SPI_DUMMY      0xFF
#define MCP4922_LDAC_LOW()     (P4OUT &= ~BIT7)
#define MCP4922_LDAC_HIGH()    (P4OUT |=  BIT7)

void SPI_Init(void);        //初始化
uint8_t SPI_Transfer(uint8_t data);     // 底层原语:交换 1 字节(一切的基础)
void SPI_WriteData(const uint8_t *pData, uint16_t len); // 发送 len 字节:换回来的字节全部丢弃
void SPI_ReadData(uint8_t *pData, uint16_t len);    // 接收 len 字节:发 dummy 去"换",换回来的存进数组
// 最实用的组合:一次完整事务 = 先发命令,再读回应
void SPI_WriteThenRead(const uint8_t *pTx, uint16_t txLen,uint8_t *pRx, uint16_t rxLen);

// === 外设 -- TLC5615
void TLC5615_Write(uint16_t v);
// === 外设 --MCP4922
void MCP4922_Write(unsigned char channel, unsigned int value);
void MCP4922_Update(void);                                          // 同步更新两路输出

#endif
