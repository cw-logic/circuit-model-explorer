#include"basic_function.h"
#include"ad9959.h"
#include"rotary_encoder.h"
#include"adc12.h"
#include"DSPLib.h"
#include"spi.h"
#include"uart.h"

/*************** 常量声明区 ******************/
#define AD9959_PHASE            0           // AD9959输出的相位大小，定义为0
#define SAMPLE_BUFFER_SIZE      1024        //采样缓冲区大小
#define SAMPLES                 1024        // FFT点数
#define OFFSET                  2048        //直流偏置
#define VOLTAGE_SCALE_K         1.5258789e-4 //FFT电压缩放系数
#define BIN_START               1           // 跳过直流bin0
#define FREQ_PER_BIN            100         // Hz/bin = 102400/1024
#define H_MIN_INPUT_MAG         0.005f      // 输入幅度有效阈值(V)，低于它认为该频点没测到，需实测调整

#define DAC_MID                 2048        // 12位DAC中点
#define DAC_MAX                 4095
#define FWD_FFT_SHIFT           10          // 正向msp_fft_fixed_q15共右移10位(1024点)
#define CHECK_PERIOD            512000      //5s检测一次未知电路模型
#define PLAY_SCALE_NOM          0.0625      //2048/32768

#define CMD_LEARN   0xAB    // 学习建模键
#define HEAD_FREQ   0xFE    // 频率帧头
#define HEAD_AMP    0xEF    // 幅度帧头
#define FRAME_TAIL  0xBC    // 帧尾
#define RESTART_BASIC   0XCE    //回到基础DDS输出

// ===== 矩形波判定参数 =====
#define SQ_MIN_RANGE      300      // 最小峰峰值(码值)，低于视为无信号
#define SQ_BAND_FRAC      0.25f    // 平台判定带：±25%幅度(吸收吉布斯振铃±9%绰绰有余)
#define SQ_MID_FRAC_MAX   0.10f    // 过渡区样本占比上限(正弦是41%，余量巨大)
#define SQ_DUTY_TOL       2.0f     // 占空比与5%栅格的最大偏差(%)

/*************** 变量定义区 ******************/
// === AD9959 ===
static uint32_t ad9959_freq = 100;      //ad9959输出信号的频率
static float   ad9959_amp = 500;        //ad9959输出信号的幅度
static volatile uint8_t freq_update_flag = 0;
static volatile uint8_t amp_update_flag = 0;
static uint8_t mode_cnt = 0;
static uint8_t amp_adjust_flag= 0;
static uint8_t freq_adjust_flag= 1;
// === 内部ADC 102.4kHz ===
#pragma DATA_SECTION(s_sample_buf1,"my_data")       //通道1数据
static int16_t s_sample_buf1[SAMPLE_BUFFER_SIZE];
static volatile uint16_t s_sample_index1 = 0;
#pragma DATA_SECTION(s_sample_buf2,"my_data")       //通道2数据
static int16_t s_sample_buf2[SAMPLE_BUFFER_SIZE];
static volatile uint16_t s_sample_index2 = 0;
static volatile uint8_t sample_start_flag = 0;
static volatile uint8_t sample_done_flag = 0;
static volatile uint8_t channel_flag = 0;

// === fft ===
static msp_fft_q15_params fftParams;
#pragma DATA_SECTION(fft_mag_buf1,"my_data")
static float fft_mag_buf1[SAMPLES/2];
#pragma DATA_SECTION(fft_mag_buf2,"my_data")
static float fft_mag_buf2[SAMPLES/2];
static uint8_t fft_calculate_flag = 0; 

// === Frequency Sweep Modeling(扫频建模) ===
static volatile uint8_t modeling_start_flag = 0;         //扫频建模开始标志
static volatile uint8_t modeling_done_flag = 0;          //扫频建模完成标志
// === 系统函数(幅频响应) ===
#pragma DATA_SECTION(sys_h_mag,"my_data")
static float sys_h_mag[SAMPLES/2];   // H[k] = |Y[k]|/|X[k]| -- 100~50kH共500个频率点

// === 滤波器类型判断 === 
typedef enum {
    FILTER_UNKNOWN = 0,
    FILTER_LOWPASS,
    FILTER_HIGHPASS,
    FILTER_BANDPASS,
    FILTER_BANDSTOP,
    FILTER_ALLPASS
} FilterType_t;
static FilterType_t filter_type = FILTER_UNKNOWN;
static float fc1,fc2;
// === 模拟滤波器的输出 ===
static volatile uint8_t simulate_filter_sample_start_flag = 0;
static volatile uint8_t simulate_filter_sample_done_flag = 0;
// === 波形复现 -- DAC输出 ===
#pragma DATA_SECTION(cmplx_buf,"my_data")
static _q15 cmplx_buf[2*SAMPLES];       // 1024点复数谱,实虚交错,4KB
#pragma DATA_SECTION(dac_table,"my_data")
static uint16_t dac_table[SAMPLES];     // 播放表(DAC码)
static msp_cmplx_fft_q15_params cfftParams; // 复数FFT参数(IFFT用)
static float    spec_block_scale = 1.0f;    // 第2步的块缩放系数
static float    play_scale =PLAY_SCALE_NOM;          // 总标定系数(第5步实测后固定)
static volatile uint8_t dac_update_flag = 0;
static volatile uint16_t index = 0;
static volatile uint32_t time_cnt = 0;
typedef struct {
    uint8_t is_square;                      // 1=矩形波
    uint8_t duty_pct;                       // 量化后的占空比: 10,15,...,50
} SquareResult_t;

// ====== 屏幕 -- 人机交互 ======
static volatile int32_t  g_freq_raw  = 0;       // 频率接收原始值和真实值相同
static volatile int32_t  g_amp_raw   = 0;       // 幅度接收原始值是真实值（1000倍）
const char *filterType_txt[]={
    "\xCE\xB4\xD6\xAA\xB5\xE7\xC2\xB7",                 // 未知电路
    "\xB5\xCD\xCD\xA8\xC2\xCB\xB2\xA8\xC6\xF7",         //低通滤波器
    "\xB8\xDF\xCD\xA8\xC2\xCB\xB2\xA8\xC6\xF7",         //高通滤波器
    "\xB4\xF8\xCD\xA8\xC2\xCB\xB2\xA8\xC6\xF7",         //带通滤波器
    "\xB4\xF8\xD7\xE8\xC2\xCB\xB2\xA8\xC6\xF7",         //带阻滤波器
    "\xC8\xAB\xCD\xA8\xC2\xCB\xB2\xA8\xC6\xF7"          //全通滤波器
};
static volatile uint8_t restart_basic_flag = 0;

/*************** 函数声明区 ******************/
void FFT_Init(void);
void FFT_Calculate(_q15 *fftbuf);
void FFT_TransToMag(_q15 *fftbuf,float *fft_mag_buf);
void Accu_Remove_DC(int16_t *sample_buffer);
float SysFunc_GetGainAtFreq(uint32_t freq_hz);
FilterType_t Filter_Classify(const float *h_mag, uint16_t len,float *fc_low, float *fc_high);
void HCurve_FillInvalid(float *h, uint16_t len);
void CFFT_Init(void);
void Spectrum_ApplyGain(const _q15 *fftbuf, const float *sys_h_mag);
void Spectrum_ToWaveform(void);
void TimerB0_Init(void);     //定时器B0触发DAC输出
void AllPass_Init(void);     //全通系统测试(测试用)
void UART_SendChar(char c);
void UART_SendString(const char *str);
void HMI_SendCmd(const char *cmd);
void HMI_SetTxt(const char *obj, const char *txt);
void HMI_SetVal(const char *obj, int32_t val);
SquareResult_t Square_Detect(const uint16_t *tbl, uint16_t n);
void Relay_Update(uint8_t want_bypass);

void main(void)
{
    WDTCTL=WDTPW|WDTHOLD;
    GPIO_Init();
    PM5CTL0 &= ~LOCKLPM5;
    Clock_SwitchToXT1_24p576MHz();      //系统时钟配置为24.576MHz
    Delay_ms(100);
    ad9959_init();
    Rotary_Encoder_Init();
    ADC_Init();
    TimerB1_Init();
    FFT_Init();
    CFFT_Init();
    SPI_Init();     //DAC
    UART_Init();    //串口屏
    TimerB0_Init();
    AllPass_Init();
    P4DIR|=BIT0;    //继电器切换

    ad9959_set(1, 100, 0, 125);
    ad9959_io_update();
    
    uint16_t k  =0;
    __bis_SR_register(GIE);     //开启全局中断
    while(1)
    {
        if(restart_basic_flag)        //一切回到最开始
        {
            restart_basic_flag = 0;
            modeling_start_flag = 0;
            TB0CCTL0 &= ~CCIE;
            P1IE = (BIT3|BIT4);
            HMI_SetTxt("t2", "\xB4\xFD\xD1\xA7\xCF\xB0");         // 待学习
            ADCCTL0 &= ~ADCENC;
            ADCIE  &=~ADCIE0;
            simulate_filter_sample_start_flag = 0;
        }
        // === DDS输出 ===
        if(freq_update_flag)
        {
            freq_update_flag =0;
            ad9959_set_freq(1,ad9959_freq);
        }
        if(amp_update_flag)
        {
            amp_update_flag =0;
            ad9959_set_amp_mv(1,ad9959_amp);
        }

        // === 学习建模 ===
        if(modeling_start_flag)
        {
            modeling_start_flag = 0;
            TB0CCTL0 &= ~CCIE;      
            P1IE &= ~(BIT3|BIT4);   
            HMI_SetTxt("t2", "\xB4\xFD\xD1\xA7\xCF\xB0");         // 待学习
            HMI_SetTxt("t2", "\xD1\xA7\xCF\xB0\xD6\xD0\xA1\xAD"); // 学习中
            for (k = 0; k < SAMPLES/2; k++) sys_h_mag[k] = -1.0f;
            for (ad9959_freq = 100;ad9959_freq <= 50000;ad9959_freq+= 100)
            {
                ad9959_set_freq(1, ad9959_freq);  
                sample_start_flag=1;       //系统稳定后，开启ADC采样        
            
                if(sample_start_flag)
                {
                    sample_start_flag =0;
                    ADCCTL0 &= ~ADCENC;
                    while (ADCCTL1 & ADCBUSY);
                    ADCMCTL0 = (ADCMCTL0 & ~ADCINCH_15) | ADCINCH_2;  // ★ 显式回到输入通道，不依赖上次残留状态
                    s_sample_index1 = 0;
                    s_sample_index2 = 0;
                    channel_flag = 0;
                    ADCIFG &= ~ADCIFG0;
                    ADCIE  |= ADCIE0;
                    ADCCTL0 |= ADCENC;      // ENC 最后置位
                }
                uint32_t timeout = 200000;               // 按主频折算，约几十 ms 量级
                while (!sample_done_flag && --timeout);
                if (timeout == 0)
                {
                    ADCIE   = 0;
                    ADCCTL0 &= ~ADCENC;

                    uint16_t t = 1000;
                    while ((ADCCTL1 & ADCBUSY) && --t);   // 有界等待，最多几十µs

                    if (ADCCTL1 & ADCBUSY)                // 等不掉 → ADC内核已卡死
                    {
                        ADCCTL0 &= ~ADCON;                // ★ 关闭ADC内核，强制退出busy
                        __delay_cycles(128);
                        ADC_Init();                       // ★ 完整重新初始化(时钟/采样模式/触发源/通道)
                    }
                    ADCIFG = 0;
                    // ad9959_freq 不动，for循环的 +=100 前先 -=100 回退，本频点重测
                    ad9959_freq -= 100;
                    continue;
                }
                sample_done_flag = 0;
                fft_calculate_flag = 1;   

                if(fft_calculate_flag)
                {
                    fft_calculate_flag = 0;
                    Accu_Remove_DC(s_sample_buf1);
                    FFT_Calculate(s_sample_buf1);
                    FFT_TransToMag(s_sample_buf1,fft_mag_buf1);

                    Accu_Remove_DC(s_sample_buf2);
                    FFT_Calculate(s_sample_buf2);
                    FFT_TransToMag(s_sample_buf2,fft_mag_buf2);

                    float gain = SysFunc_GetGainAtFreq(ad9959_freq);
                    if (gain >= 0.0f)
                    {
                        sys_h_mag[ad9959_freq/FREQ_PER_BIN]=gain;
                    }
                }
            }
            modeling_done_flag = 1;
            HMI_SetTxt("t2", "\xD1\xA7\xCF\xB0\xCD\xEA\xB3\xC9");  // 学习完成
        }
        // === 滤波器类型 ===
        if(modeling_done_flag)
        {
            modeling_done_flag = 0;
            HCurve_FillInvalid(sys_h_mag,SAMPLES/2);
            filter_type = Filter_Classify(sys_h_mag,500,&fc1,&fc2);
            //TODO:发送滤波器类型
            HMI_SetTxt("t1", filterType_txt[filter_type]);
            simulate_filter_sample_start_flag = 1;
        }
        if(simulate_filter_sample_start_flag)
        {
            simulate_filter_sample_start_flag = 0;
            s_sample_index1 = 0;
            channel_flag = 2;
            ADCCTL0|=ADCENC;    //开始采集
            ADCIFG&=~ADCIFG0;
            ADCIE|=ADCIE0_1;
        }
        if(simulate_filter_sample_done_flag)
        {
            simulate_filter_sample_done_flag=0;
            Accu_Remove_DC(s_sample_buf1);
            FFT_Calculate(s_sample_buf1);
            
            Spectrum_ApplyGain((const _q15 *)s_sample_buf1, sys_h_mag);
            Spectrum_ToWaveform(); 
            SquareResult_t wave_type =Square_Detect(dac_table,SAMPLES);
            Relay_Update(wave_type.is_square);
            dac_update_flag = 1;
        }
        if(dac_update_flag)
        {
            dac_update_flag = 0;
            index = 0;
            TB0CCTL0&=~CCIFG;    //开启定时器中断触发DAC采样
            TB0CCTL0|=CCIE;
        }
    }
}

/*********** 中断系统 ************/
// ===== 旋转编码器控制 ====
#pragma vector=PORT1_VECTOR
__interrupt void Port_1(void)
{
    switch(P1IV)
    {
        case P1IV_P1IFG3:
            if(freq_adjust_flag)
            {
                if(P2IN & BIT4) {         // 逆时针，幅度减小
                    if(ad9959_freq >= 200) ad9959_freq -= 100;
                } else {                  // 顺时针，幅度增大
                    ad9959_freq+=100;
                }
                freq_update_flag =1;
            }else if(amp_adjust_flag)
            {
                if(P2IN & BIT4) {         // 逆时针，幅度减小
                    if(ad9959_amp>2.5)   ad9959_amp-=1.25;
                } else {                  // 顺时针，幅度增大
                    ad9959_amp+=1.25;
                    if(ad9959_amp>=500.0f) ad9959_amp = 500.0f;
                }
                amp_update_flag =1;
            }

        break;

        case P1IV_P1IFG4:
            mode_cnt++;
            if (mode_cnt == 1) {
                amp_adjust_flag = 1;
                freq_adjust_flag=0;
            } else {
                amp_adjust_flag = 0;
                freq_adjust_flag=1;
                mode_cnt = 0;
            }
        break;

        default: break;
    }
}
// ===== ADC采样中断 ======
#pragma vector=ADC_VECTOR
__interrupt void ADC_ISR(void)
{
    switch(ADCIV)
    {
        case ADCIV__ADCIFG0:
            if(channel_flag == 0)   //通道二（输入）
            {
                s_sample_buf1[s_sample_index1++] = (int16_t)(((int16_t)ADCMEM0 - OFFSET) << 3);       //去直流偏置，并转换为Q15格式

                if(s_sample_index1>=SAMPLE_BUFFER_SIZE)
                {
                    s_sample_index1 = 0;
                    channel_flag = 1;
                    while (ADCCTL1 & ADCBUSY);   // 新转换若在飞，等它转完（最多几µs，安全）
                    ADCCTL0 &= ~ADCENC;          // 在触发间隙清ENC，绝不打断转换
                    ADCIFG  &= ~ADCIFG0;         // 丢弃刚转完但不属于本缓冲的那个样本
                    ADCMCTL0 = (ADCMCTL0 & ~ADCINCH_15) | ADCINCH_1;
                    ADCCTL0 |= ADCENC;
                }
            }
            else if(channel_flag == 1)   //通道一（输出）
            {
                s_sample_buf2[s_sample_index2++] = (int16_t)(((int16_t)ADCMEM0 - OFFSET) << 3);       //去直流偏置，并转换为Q15格式

                if(s_sample_index2>=SAMPLE_BUFFER_SIZE)
                {
                    s_sample_index2 = 0;
                    channel_flag = 3;
                    while (ADCCTL1 & ADCBUSY);   // 新转换若在飞，等它转完（最多几µs，安全）
                    ADCCTL0 &= ~ADCENC;          // 在触发间隙清ENC，绝不打断转换
                    ADCIFG  &= ~ADCIFG0;         // 丢弃刚转完但不属于本缓冲的那个样本
                    ADCMCTL0 = (ADCMCTL0 & ~ADCINCH_15) | ADCINCH_2;
                    sample_done_flag = 1;
                    ADCIE&=~ADCIE0_1;
                }
            }
            else if(channel_flag == 2)   //通道二（信号发生器输入）
            {
                s_sample_buf1[s_sample_index1++] = (int16_t)(((int16_t)ADCMEM0 - OFFSET) << 3);       //去直流偏置，并转换为Q15格式

                if(s_sample_index1>=SAMPLE_BUFFER_SIZE)
                {
                    s_sample_index1 = 0;
                    channel_flag = 3;
                    ADCCTL0&=~ADCENC;             
                    ADCMCTL0 &= ~ADCINCH_1;         
                    ADCMCTL0 |= ADCINCH_2; 
                    simulate_filter_sample_done_flag = 1;
                    ADCIE&=~ADCIE0_1;
                }
            }
        break;
        default:    break;
    }
}
// ====== DAC输出中断 =====
#pragma vector=TIMER0_B0_VECTOR
__interrupt void TB0_CCR0_ISR(void)
{

    MCP4922_Write(0, dac_table[index++]);
    if (index >= SAMPLES) index = 0;
    if (++time_cnt >= CHECK_PERIOD) { time_cnt = 0;simulate_filter_sample_start_flag = 1;TB0CCTL0&=~CCIE; }
}
// ====== 屏幕数据接收中断====== 
#pragma vector = EUSCI_A0_VECTOR
__interrupt void UART_ISR(void)
{
    static uint8_t state = 0;
    static uint8_t head  = 0;
    static uint8_t idx   = 0;
    static uint8_t data[4];

    if (UCA0IFG & UCRXIFG)
    {
        uint8_t c = UCA0RXBUF;//读 UCA0RXBUF 取出字节

        switch (state)
        {
        case 0:
            if(c==RESTART_BASIC)    restart_basic_flag = 1;
            else if (c == CMD_LEARN)//收到 AB
            {
                modeling_start_flag = 1;
            }
            else if (c == HEAD_FREQ || c == HEAD_AMP)//收到 FE 或 EF
            {
                head = c; idx = 0; state = 1;
            }
            break;

        case 1://收数据态：来一个存一个。这里不判断字节内容因为数据本身可能恰好等于 0xAB/0xBC（如 val=10000=0x2710 含 0x10、0x27），靠"数满 4 个"定界而不是找特殊值存满 4 个，转到验尾态。
            data[idx++] = c;
            if (idx >= 4) state = 2;
            break;

        case 2:
            if (c == FRAME_TAIL)//第 6 个字节必须是 BC 才算合法帧
            {
                int32_t v = (int32_t)( (uint32_t)data[0]
                                     | ((uint32_t)data[1] << 8)
                                     | ((uint32_t)data[2] << 16)
                                     | ((uint32_t)data[3] << 24) );//小端序拼装：屏幕 prints x0.val,0 先发低字节，所以 data[0] 是最低 8 位不移位，data[1] 左移 8……先转 uint32_t 再移位是防止 8 位值直接移 24 位溢出/符号扩展出错，拼完整体转回有符号。
                if (head == HEAD_FREQ) {  g_freq_raw = v; freq_update_flag = 1;ad9959_freq =  g_freq_raw;}//通过头部判断接收到的数据是频率还是幅度
                else if (head == HEAD_AMP)  {g_amp_raw = v; amp_update_flag  = 1;ad9959_amp = g_amp_raw/8.0f; }
            }
            state = 0;
            break;

        default:
            state = 0;
            break;
        }
    }
}

/************ 函数定义 ***************/

// === FFT函数 ===
void FFT_Calculate(_q15 *fftbuf)
{
    MAP_msp_fft_fixed_q15(&fftParams, fftbuf);
}
void FFT_Init(void)
{
    /* 配置FFT参数 */
    fftParams.length       = SAMPLES;
    fftParams.bitReverse   = true;
    fftParams.twiddleTable = MAP_msp_cmplx_twiddle_table_2048_q15;
}
void FFT_TransToMag(_q15 *fftbuf,float *fft_mag_buf)
{
    uint16_t k=0;
    for(k=0;k<SAMPLES/2;k++)
    {
        int16_t re = fftbuf[2*k];
        int16_t img = fftbuf[2*k+1];
        // === V ===
        fft_mag_buf[k]=(float)sqrtf((float)re*re+(float)img*img)*VOLTAGE_SCALE_K;   //峰值电压
    }
}
void Accu_Remove_DC(int16_t *sample_buffer)
{
    int32_t sum = 0;
    uint16_t i = 0;
    for (i = 0; i < SAMPLES; i++) sum += sample_buffer[i];
    int32_t mean = (sum >= 0) ? (sum + SAMPLES/2) / SAMPLES
                              : (sum - SAMPLES/2) / SAMPLES;

    for (i = 0; i < SAMPLES; i++)
        sample_buffer[i]-=(int16_t)mean;
}
// ==== 滤波器 ====
float SysFunc_GetGainAtFreq(uint32_t freq_hz)
{
    uint16_t bin;
    float x_mag, y_mag;

    /* 1. 频率 -> bin 序号(四舍五入) */
    bin = (uint16_t)((freq_hz + FREQ_PER_BIN/2) / FREQ_PER_BIN);

    /* 2. 范围检查：bin0是直流，最高只到 SAMPLES/2-1 */
    if (bin == 0 || bin >= SAMPLES/2)
        return -1.0f;

    /* 3. 取输入/输出在该频点的幅度
          考虑频谱泄漏，取 bin 及左右邻居中的最大值更稳 */
    x_mag = fft_mag_buf1[bin];
    if (fft_mag_buf1[bin-1] > x_mag) x_mag = fft_mag_buf1[bin-1];
    if (fft_mag_buf1[bin+1] > x_mag) x_mag = fft_mag_buf1[bin+1];

    y_mag = fft_mag_buf2[bin];
    if (fft_mag_buf2[bin-1] > y_mag) y_mag = fft_mag_buf2[bin-1];
    if (fft_mag_buf2[bin+1] > y_mag) y_mag = fft_mag_buf2[bin+1];

    /* 4. 输入太弱则无效，避免除0/噪声除噪声 */
    if (x_mag < H_MIN_INPUT_MAG)
        return -1.0f;

    /* 5. 增益 = 输出/输入 */
    return y_mag / x_mag;
}

/**
 * @brief  根据幅频响应数组判断滤波器类型
 * @param  h_mag     系统函数幅度数组
 * @param  len       数组长度(有效频点数)
 * @param  fc_low    输出: 下截止频率(Hz)，无则为-1
 * @param  fc_high   输出: 上截止频率(Hz)，无则为-1
 */
FilterType_t Filter_Classify(const float *h_mag, uint16_t len,float *fc_low, float *fc_high)
{
    uint16_t k;
    float h_max = 0.0f;
    uint16_t k_max = BIN_START;

    *fc_low  = -1.0f;
    *fc_high = -1.0f;

    /* 1. 找最大增益及其位置(跳过直流) */
    for (k = BIN_START; k < len; k++)
    {
        if (h_mag[k] > h_max) { h_max = h_mag[k]; k_max = k; }
    }
    if (h_max <= 0.0f) return FILTER_UNKNOWN;

    float th = h_max * 0.7071f;    // -3dB 门限

    /* 2. 判断低频端和高频端是否在通带内
          用一小段的平均值，抗单点噪声 */
    #define EDGE_AVG_N  4
    float low_avg = 0.0f, high_avg = 0.0f;
    for (k = 0; k < EDGE_AVG_N; k++)
    {
        low_avg  += h_mag[BIN_START + k];
        high_avg += h_mag[len - 1 - k];
    }
    low_avg  /= EDGE_AVG_N;
    high_avg /= EDGE_AVG_N;

    uint8_t low_pass_edge  = (low_avg  >= th);   // 低频端是通带?
    uint8_t high_pass_edge = (high_avg >= th);   // 高频端是通带?

    /* 3. 找 -3dB 穿越点(从最大值位置向两边扫) */
    for (k = k_max; k > BIN_START; k--)          // 向低频找下截止
    {
        if (h_mag[k] < th) { *fc_low = (k + 0.5f) * FREQ_PER_BIN; break; }
    }
    for (k = k_max; k < len - 1; k++)            // 向高频找上截止
    {
        if (h_mag[k] < th) { *fc_high = (k - 0.5f) * FREQ_PER_BIN; break; }
    }

    /* 4. 分类 */
    if (low_pass_edge && !high_pass_edge)  return FILTER_LOWPASS;
    if (!low_pass_edge && high_pass_edge)  return FILTER_HIGHPASS;
    if (!low_pass_edge && !high_pass_edge) return FILTER_BANDPASS;

    /* 两端都通: 全通 or 带阻，看中间有没有明显凹陷 */
    {
        float h_min = h_max;
        for (k = BIN_START + EDGE_AVG_N; k < len - EDGE_AVG_N; k++)
        {
            if (h_mag[k] < h_min) h_min = h_mag[k];
        }
        if (h_min < h_max * 0.3f)     // 凹陷超过约-10dB，判为带阻
            return FILTER_BANDSTOP;
        else
            return FILTER_ALLPASS;
    }
}

/**
 * @brief  清洗幅频曲线: 头部平推 + 中间线性插值 + 尾部平推
 * @param  h    曲线数组，无效点约定为负值(-1.0f)
 * @param  len  数组长度 (SAMPLES/2 = 512)
 */
void HCurve_FillInvalid(float *h, uint16_t len)
{
    uint16_t k, kfirst, klast, kl, kr;

    /* 1. 找第一个、最后一个有效点 */
    for (kfirst = 0; kfirst < len && h[kfirst] < 0.0f; kfirst++);
    if (kfirst >= len) return;                    // 全无效，直接放弃
    for (klast = len - 1; h[klast] < 0.0f; klast--);

    /* 2. 头部平推(自动包含直流点h[0]) */
    for (k = 0; k < kfirst; k++)  h[k] = h[kfirst];

    /* 3. 尾部平推(自动包含50kHz以上没扫到的部分) */
    for (k = klast + 1; k < len; k++)  h[k] = h[klast];

    /* 4. 中间无效段线性插值(此时k=0一定有效，kl=k-1安全) */
    for (k = kfirst + 1; k < klast; k++)
    {
        if (h[k] >= 0.0f) continue;
        kl = k - 1;                                // 左邻必有效(边填边扫)
        for (kr = k + 1; h[kr] < 0.0f; kr++);      // 右有效点必存在(klast兜底)
        h[k] = h[kl] + (h[kr] - h[kl]) * (float)(k - kl) / (float)(kr - kl);
    }
}

// === DAC输出波形 ===
void CFFT_Init(void)
{
    cfftParams.length       = SAMPLES;      // 1024点复数
    cfftParams.bitReverse   = true;
    cfftParams.twiddleTable = MAP_msp_cmplx_twiddle_table_2048_q15; // 表长≥点数即可复用
}

static inline _q15 sat_q15(int32_t x)
{
    if (x >  32767) return  32767;
    if (x < -32768) return -32768;
    return (_q15)x;
}

void Spectrum_ApplyGain(const _q15 *fftbuf, const float *sys_h_mag)
{
    uint16_t k;
    float re, im, g, s;
    float sum_abs = 1e-9f;      // 防除0

    /* --- 第一遍: 求乘增益后全谱幅度总和(时域峰值的上界) --- */
    for (k = 1; k < SAMPLES/2; k++)
    {
        g  = sys_h_mag[k];
        re = (float)fftbuf[2*k]   * g;
        im = (float)fftbuf[2*k+1] * g;
        sum_abs += fabsf(re) + fabsf(im);   // |re|+|im| ≥ 幅度,偏保守,安全
    }
    sum_abs *= 2.0f;                        // 负频率镜像贡献相同,×2

    s = 29491.0f / sum_abs;     // 保证IFFT补偿后时域峰值 ≤ 0.9满量程,绝不饱和
    spec_block_scale = s;

    /* --- 第二遍: 与原来完全相同 --- */
    cmplx_buf[0] = 0;  cmplx_buf[1] = 0;
    cmplx_buf[2*(SAMPLES/2)] = 0;  cmplx_buf[2*(SAMPLES/2)+1] = 0;

    for (k = 1; k < SAMPLES/2; k++)
    {
        int32_t re_i, im_i;
        g = sys_h_mag[k] * s;
        re = (float)fftbuf[2*k]   * g;
        im = (float)fftbuf[2*k+1] * g;
        re_i = (int32_t)(re + (re >= 0 ? 0.5f : -0.5f));
        im_i = (int32_t)(im + (im >= 0 ? 0.5f : -0.5f));

        cmplx_buf[2*k]   = sat_q15(re_i);
        cmplx_buf[2*k+1] = sat_q15(im_i);
        cmplx_buf[2*(SAMPLES-k)]   = sat_q15(re_i);
        cmplx_buf[2*(SAMPLES-k)+1] = sat_q15(-im_i);
    }
}

void Spectrum_ToWaveform(void)
{
    uint16_t k;
    float restore, v;

    /* ① 原生IFFT: 传入正向FFT的移位数,幅度补偿在函数内部完成 */
    msp_cmplx_ifft_auto_q15(&cfftParams, (int16_t *)cmplx_buf, FWD_FFT_SHIFT);

    /* ② 恢复系数只剩两项: 标定系数 ÷ 块缩放(不再有2^shift项!) */
    restore = play_scale / spec_block_scale;

    for (k = 0; k < SAMPLES; k++)
    {
        v = (float)cmplx_buf[2*k] * restore;      // 实部在偶下标
        int32_t code = (int32_t)v +DAC_MID ;
        if (code < 0)       code = 0;
        if (code > DAC_MAX) code = DAC_MAX;
        dac_table[k] = (uint16_t)code;
    }
}

void TimerB0_Init(void)
{
    TB0CTL  = TBSSEL__SMCLK | TBCLR | MC__UP;
    TB0CCR0 = 239;
}

void AllPass_Init(void)     //全通系统测试(测试用)
{
    uint16_t i = 0;
    for(i=0;i<SAMPLES/2;i++)
    {
        sys_h_mag[i]=1.0f;
    }
}

// ===== 屏幕 ======
void UART_SendChar(char c)
{
    while (!(UCA0IFG & UCTXIFG));       //死等发送缓冲空标志 UCTXIFG 变 1
    UCA0TXBUF = c;
}
void UART_SendString(const char *str)
{
    while (*str)
        UART_SendChar(*str++);   // 注意解引用，
}
void HMI_SendCmd(const char *cmd)
{
    UART_SendString(cmd);
    UART_SendChar(0xFF);
    UART_SendChar(0xFF);
    UART_SendChar(0xFF);
}
//===========一个发文本，一个发数据=================
void HMI_SetTxt(const char *obj, const char *txt)//示例输入（"t2"，"学习中..."）
{
    char buf[64];
    sprintf(buf, "%s.txt=\"%s\"", obj, txt);
    HMI_SendCmd(buf);
}
void HMI_SetVal(const char *obj, int32_t val)//示例输入（"x1"，2）注意，因为幅度有三个小数点，所以2对应0.0002，同理5对应0.0005
{
    char buf[32];
    sprintf(buf, "%s.val=%ld", obj, (long)val);
    HMI_SendCmd(buf);
}

SquareResult_t Square_Detect(const uint16_t *tbl, uint16_t n)
{
    SquareResult_t r = {0, 0};
    uint16_t i, vmin = 4095, vmax = 0;

    /* 1. 求 min/max，幅度太小直接判否 */
    for (i = 0; i < n; i++) {
        if (tbl[i] < vmin) vmin = tbl[i];
        if (tbl[i] > vmax) vmax = tbl[i];
    }
    if ((uint16_t)(vmax - vmin) < SQ_MIN_RANGE) return r;

    /* 2. 以中点粗分两簇，求两平台的均值电平
          (用簇均值而不是min/max定平台，抗吉布斯尖峰) */
    uint16_t mid = (vmax + vmin) >> 1;
    uint32_t sum_hi = 0, sum_lo = 0;
    uint16_t cnt_hi = 0, cnt_lo = 0;
    for (i = 0; i < n; i++) {
        if (tbl[i] > mid) { sum_hi += tbl[i]; cnt_hi++; }
        else              { sum_lo += tbl[i]; cnt_lo++; }
    }
    if (cnt_hi == 0 || cnt_lo == 0) return r;
    float h_avg = (float)sum_hi / cnt_hi;
    float l_avg = (float)sum_lo / cnt_lo;
    float band  = (h_avg - l_avg) * SQ_BAND_FRAC;

    /* 3. 统计平台带外(过渡区)样本占比 */
    uint16_t n_plateau = 0;
    for (i = 0; i < n; i++) {
        float v = (float)tbl[i];
        if ((v > h_avg - band && v < h_avg + band) ||
            (v > l_avg - band && v < l_avg + band))
            n_plateau++;
    }
    if ((float)(n - n_plateau) > (float)n * SQ_MID_FRAC_MAX)
        return r;                          // 过渡样本太多 → 正弦/三角

    /* 4. 占空比 = 高于中线的样本占比，量化到5%栅格 */
    float duty = 100.0f * (float)cnt_hi / (float)n;
    if (duty > 50.0f) duty = 100.0f - duty;          
    uint8_t d5 = (uint8_t)(duty / 5.0f + 0.5f) * 5;
    if (d5 < 10 || d5 > 50) return r;                
    if (fabsf(duty - d5) > SQ_DUTY_TOL) return r;
    r.is_square = 1;
    r.duty_pct  = d5;
    return r;
}

void Relay_Update(uint8_t want_bypass)
{
    static uint8_t last_want = 0xFF, stable_cnt = 0, cur_state = 0;

    if (want_bypass == last_want) {
        if (stable_cnt < 2) stable_cnt++;
    } else {
        stable_cnt = 1;
        last_want  = want_bypass;
    }
    if (stable_cnt >= 2 && cur_state != want_bypass) {
        cur_state = want_bypass;
        if (cur_state) P4OUT |=  BIT0;   // 旁路LPF，直通输出(引脚按实际改)
        else           P4OUT &= ~BIT0;
    }
}
