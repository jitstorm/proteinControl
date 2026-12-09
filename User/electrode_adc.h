#ifndef ELECTRODE_ADC_H
#define ELECTRODE_ADC_H

#include "stm32f10x.h"

/** 电极电压回包的状态，标识正向和反向采样是否均已完成。 */
typedef enum
{
    /** 两个方向均采样成功，两个电压字段有效。 */
    ELECTRODE_RESULT_OK = 0,
    /** 初始化、脉冲计时或 ADC 转换失败，本轮电压字段无效。 */
    ELECTRODE_RESULT_ERROR = 1
} ElectrodeResult;

/**
 * 初始化 PB4/PB3 电极驱动和 PA2 采样通道，上电时将两路驱动置低。
 *
 * 由主循环在 Delay_Init、Timer2_Init 和串口引脚重映射完成后调用。
 *
 * @return ADC1 校准完成返回 SUCCESS。校准超时会复位 ADC1 并返回 ERROR，测量请求可重试初始化。
 */
ErrorStatus ElectrodeAdc_Init(void);

/**
 * 按串口请求对电极 A、B 执行一轮双向采样，分别输出 PA2 的电压。
 *
 * 主循环在 Delay_Init 和 Timer2_Init 后调用。PB4、PB3 分别通过
 * 47 kΩ 电阻驱动电极 A、B，每个方向激励 5 ms，PA2 在脉冲结束前各采一次。
 * 退出时将两路驱动拉低，消除持续加在电极间的激励。
 *
 * @param forward_mv 成功时输出 PB4 高、PB3 低时的 PA2 电压，单位为 mV。
 * @param reverse_mv 成功时输出 PB4 低、PB3 高时的 PA2 电压，单位为 mV。
 * @return 两个方向均完成时返回成功。参数为空或采样失败时返回错误，输出参数不写入。
 */
ElectrodeResult ElectrodeAdc_Measure(uint16_t *forward_mv, uint16_t *reverse_mv);

#endif
