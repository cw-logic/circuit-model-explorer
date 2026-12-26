#include <msp430.h>
#include <stdint.h>
#include "ad9959.h"

//D3接地，PD接地，不用调制功能P0-3接地
#define CS_L    (P5OUT &= ~BIT4)
#define CS_H    (P5OUT |=  BIT4)
#define SCK_L   (P5OUT &= ~BIT0)   //clk
#define SCK_H   (P5OUT |=  BIT0)
#define SD0_L   (P5OUT &= ~BIT1)   //D0
#define SD0_H   (P5OUT |=  BIT1)
#define UP_L    (P5OUT &= ~BIT2)   //UPD
#define UP_H    (P5OUT |=  BIT2)
#define RST_L   (P5OUT &= ~BIT3)   //RST
#define RST_H   (P5OUT |=  BIT3)

#define SYSCLK  500000000.0        // 25MHz晶振 x20 PLL

// ---- 底层：SPI模式0，MSB在前 ----
static void spi_byte(uint8_t b)    // 发送一个字节8位二进制
{
    uint8_t i;
    for (i = 0; i < 8; i++) {
        if (b & 0x80)              // 先把最高位放到数据线上
            SD0_H;
        else
            SD0_L;
        SCK_H;                     // 拉高时钟,AD9959在上升沿读走这一位
        b <<= 1;                   // 左移,准备下一位
        SCK_L;                     // 时钟回低
    }
}

// 写一个寄存器：AD9959通信格式固定为"1个指令字节 + N个数据字节"
static void wr_reg(uint8_t addr, const uint8_t *dat, uint8_t n)
{
    CS_L;                          // 拉低片选,开始一次传输
    spi_byte(addr);                // 第1字节=指令字节:最高位0表示"写",低5位是寄存器地址
    while (n--)
        spi_byte(*dat++);          // 后面跟n个数据字节
    CS_H;                          // 拉高片选,结束
}

// AD9959收到的数据先存在缓冲寄存器,IO_UPDATE上升沿才一次性搬进活动寄存器
// 可以先把多个通道都写好,再用一个脉冲让它们同时生效
void ad9959_io_update(void)
{
    UP_H;
    __delay_cycles(48);            // MCLK=1MHz时约48us，远大于1个SYNC_CLK周期，足够
    UP_L;
}

// ---- 初始化（只在上电时调用一次！）----
void ad9959_init(void)
{
    CS_H; SCK_L; SD0_L; UP_L; RST_L;   // 先定好电平再开输出,防止RST引脚毛刺误复位
    P5DIR |= BIT0 | BIT1 | BIT2 | BIT3 | BIT4;
    __delay_cycles(100000);
    RST_H;
    __delay_cycles(1000);
    RST_L;                         // 复位脉冲（约1ms，足够）
    __delay_cycles(1000);

    // FR1: VCO增益=1, PLL=20倍 (25MHz -> 500MHz)
    // 0xD0 = 1101 0000b, bit7=1: VCO增益高档(系统时钟255~500MHz时必须置1)
    // bit6~2 = 10100b = 20: PLL倍频20倍, 25MHz x 20 = 500MHz
    uint8_t fr1[3] = {0xD0, 0x00, 0x00};
    wr_reg(0x01, fr1, 3);
    ad9959_io_update();

    __delay_cycles(2000);          // 关键：等待PLL锁定（手册典型1ms，这里约2ms）

}


//实时控制部分
static void select_ch(unsigned char ch)//下面的三个函数只是把ad9959_set拆开来了而已后面跟了一个生效的函数 ad9959_io_update();ad9959_set在代码最后，有详细批注
{
    unsigned char csr[1];
    csr[0] = (0x10 << ch) | 0x02;
    wr_reg(0x00, csr, 1);
}

void ad9959_set_freq(unsigned char ch, float freq)
{
    unsigned char ftw[4];
    unsigned long f = (unsigned long)(freq * 4294967296.0 / SYSCLK + 0.5);

    select_ch(ch);
    ftw[0] = f >> 24; ftw[1] = f >> 16; ftw[2] = f >> 8; ftw[3] = f;
    wr_reg(0x04, ftw, 4);        // CFTW0
    ad9959_io_update();          // 立即生效
}

void ad9959_set_phase(unsigned char ch, float phi_deg)
{
    unsigned char pow[2];
    unsigned int p = (unsigned int)(phi_deg * 16384.0 / 360.0 + 0.5) & 0x3FFF;

    select_ch(ch);
    pow[0] = p >> 8; pow[1] = p;
    wr_reg(0x05, pow, 2);        // CPOW0
    ad9959_io_update();
}

void ad9959_set_amp(unsigned char ch, unsigned int amp)
{
    unsigned char acr[3];
    if (amp > 1023) amp = 1023;

    select_ch(ch);
    acr[0] = 0x00;
    acr[1] = 0x10 | ((amp >> 8) & 0x03);   // bit12 使能幅度倍乘
    acr[2] = amp & 0xFF;
    wr_reg(0x06, acr, 3);        // ACR
    ad9959_io_update();
}
// ================== 幅度换算(mV版) ==================
// 实测满幅(amp=1023)输出幅度。如果四个通道实测不一样,
// 可以分别填,比如变压器通道和运放通道增益不同
static const float fs_mv[4] = {528.0, 528.0, 528.0, 528.0};//根据四个通道实际满幅度输出设置

// 把毫伏换算成0~1023的幅度字
static unsigned int mv_to_amp(unsigned char ch, float mv)
{
    if (mv < 0.0) mv = 0.0;
    if (mv > fs_mv[ch]) mv = fs_mv[ch];          // 超过满幅按满幅算(硬件上限)
    return (unsigned int)(mv / fs_mv[ch] * 1023.0 + 0.5);  // 四舍五入
}

// ---- 新函数1:直接输入毫伏,实时调幅 ----
// 例: ad9959_set_amp_mv(1, 260.0);  → 通道1输出约260mV
void ad9959_set_amp_mv(unsigned char ch, float mv)
{
    ad9959_set_amp(ch, mv_to_amp(ch, mv));       // 复用原函数,写ACR+update
}

// ---- 设置某通道的频率/相位/幅度 ----
// ch: 0~3, phi_deg: 0~360, amp: 0~1023
void ad9959_set(uint8_t ch, float freq, float phi_deg,  float amp)
{
    uint8_t csr = (uint8_t)(0x10 << ch) | 0x02;   // 选中通道, ch=0→0x10, ch=1→0x20, ch=2→0x40, ch=3→0x80
    wr_reg(0x00, &csr, 1);

    uint32_t ftw = (uint32_t)(freq / SYSCLK * 4294967296.0 + 0.5);  // 四舍五入
    uint8_t f[4] = { ftw>>24, ftw>>16, ftw>>8, ftw };  // 32位拆4字节,高字节在前(MSB先发)
    //f[4] 把 32 位数拆成 4 个字节、高字节在前:ftw>>24 取最高 8 位,
    //ftw>>16 取次高 8 位(赋给 uint8_t 时自动只留低 8 位),依此类推——因为 SPI 一次只能发 8 位,而 AD9959 要求 MSB 先发;
    wr_reg(0x04, f, 4);                    // CFTW0 频率字

    uint16_t pw = (uint16_t)(phi_deg / 360.0 * 16384.0+ 0.5) & 0x3FFF;  // 只保留低14位
    uint8_t p[2] = { pw>>8, pw };
    wr_reg(0x05, p, 2);                    // CPOW0 相位字(14位)

   // uint8_t a[3] = { 0x00, 0x10 | ((amp>>8) & 0x03), amp };  // 高2位加掩码,超过1023的位被丢弃
    //wr_reg(0x06, a, 3);                    // ACR 幅度
    ad9959_set_amp_mv( ch, amp);
}
