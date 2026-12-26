#ifndef AD9959_H_
#define AD9959_H_

#include <stdint.h>
/*===============端口接线=================
  D0口接P5.1  ； 
  CLK接P5.0   ；
  CS口接P5.4  ；
  UPD接P5.2   ；
  RST接P5.3   ；
  其余除去G和S.C端口全部接地。
==================注意=================
 1.__delay_cycles(50000);        // 上电等待约50ms,等AD9959电源和晶振稳定
  2.幅度、频率、和相位传可传整数和小数，
  3.通道ch范围0-3，幅度范围0-520mv，频率单位HZ，相位单位度。
  4.ad9959_set_freq、ad9959_set_phase、ad9959_set_amp_mv分别调整频率、相位、幅度。
  5. ad9959_set是通道、频率、相位、幅度一起设置，配置完要在后面加ad9959_io_update();
  6.ad9959_init();                 只初始化一次
*/

// ---- 对外接口 ----
// 初始化（只在上电时调用一次！内部含复位和PLL配置）
void ad9959_init(void);

// 设置某通道的频率/相位/幅度
// 通道ch: 0~3, 频率freq: （float型）Hz, 相位phi_deg: 0~360, 幅度amp: 0~1023
void ad9959_set(uint8_t ch, float freq, float phi_deg,  float amp);//一起配置但是这个函数配置完记得加ad9959_io_update，更新。

// UPDATE脉冲：让之前写入的所有通道配置同时生效
void ad9959_io_update(void);
//实时调节
void ad9959_set_freq(unsigned char ch, float freq);        // 单独调频，输入（通道，频率），频率是float型，无需加ad9959_io_update
void ad9959_set_phase(unsigned char ch, float phi_deg);    // 单独调相，输入（通道，相位），相位也是float型，无需ad9959_io_update
void ad9959_set_amp_mv(unsigned char ch, float mv);        //单独调幅
// === 工具函数
static unsigned int mv_to_amp(unsigned char ch, float mv);//这个是内置在ad9959_set_amp_mv中的，实际使用时不管他
void ad9959_set_amp(unsigned char ch, unsigned int amp);    // 单独调幅 0~1023原始版本，可以不用！！！！，输入（通道，幅度），幅度是整型，无需ad9959_io_update
/*调幅promax版！！！！！！！！！！！！！！！输入（通道，幅度（mv）），满幅度输出设置成了520mv，可以在static const float表中修改，无需ad9959_io_update*/
#endif /* AD9959_H_ */
