#include"rotary_encoder.h"

void Rotary_Encoder_Init(void)
{
    EC11_PORT_DIR&=~(EC11_PHASE_A_Freq+EC11_PRESS_SW_Freq);
    EC11_PORT_REN|=(EC11_PHASE_A_Freq+EC11_PRESS_SW_Freq);
    EC11_PORT_OUT|=(EC11_PHASE_A_Freq+EC11_PRESS_SW_Freq);
    P2DIR&=~BIT4;   // == B_Phase
    P2REN|=BIT4;
    P2OUT|=BIT4;
    /* 上升沿触发 */
    EC11_PORT_IES&=~(EC11_PHASE_A_Freq);
    /* 下降沿触发 */
    EC11_PORT_IES|=EC11_PRESS_SW_Freq;
    EC11_PORT_IFG&=~(EC11_PHASE_A_Freq+EC11_PRESS_SW_Freq);
    EC11_PORT_IE|=EC11_PHASE_A_Freq+EC11_PRESS_SW_Freq;
}
