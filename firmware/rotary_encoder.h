#ifndef __ROTARY_ENCODER_H
#define __ROTARY_ENCODER_H

#include"basic_function.h"

// === 引脚标注 == 
// PHASE_A -- P1.3
// PHASE_B -- P2.4
// PHASE_C -- P1.4

#define EC11_PHASE_A_Freq    BIT3
// #define EC11_PHASE_B_Freq    BIT2
#define EC11_PRESS_SW_Freq   BIT4

#define EC11_PORT_DIR        P1DIR
#define EC11_PORT_REN        P1REN
#define EC11_PORT_OUT        P1OUT
#define EC11_PORT_IN         P1IN
#define EC11_PORT_IES        P1IES
#define EC11_PORT_IE         P1IE
#define EC11_PORT_IFG        P1IFG

void Rotary_Encoder_Init(void);

#endif
