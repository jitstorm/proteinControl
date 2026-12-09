#include "electrode_adc.h"
#include "DELAY.h"
#include "time.h"

/* ADC1 上电稳定等待，单位为微秒。 */
#define ELECTRODE_ADC_STARTUP_US 2u
/* 使用 TIM2 的 1 ms 时基给 ADC1 的两个校准阶段分别设定等待上限。 */
#define ELECTRODE_ADC_TIMEOUT_MS 2u
/* 用户要求每个方向激励 5 ms，按 DWT 周期计时所需的微秒表示。 */
#define ELECTRODE_PULSE_US 5000u
/* 在脉冲结束前 20 µs 进入采样窗口，使高阻输入在接近脉冲末尾时采样。 */
#define ELECTRODE_SAMPLE_WINDOW_US 20u
/* ADC1 在 12 MHz 下采样加转换约需 5.67 µs，保留 8 µs 覆盖触发延迟和软件开销。 */
#define ELECTRODE_MIN_CONVERSION_US 8u
/* 按原理图的标称 3.3 V 换算 ADC 电压，单位为 mV。 */
#define ELECTRODE_ADC_REFERENCE_MV 3300u
#define ELECTRODE_ADC_FULL_SCALE 4095u
#define ELECTRODE_PIN_A GPIO_Pin_4
#define ELECTRODE_PIN_B GPIO_Pin_3
#define ELECTRODE_PINS (ELECTRODE_PIN_A | ELECTRODE_PIN_B)
/* 工程使用的 CMSIS 头文件未声明 Cortex-M3 DWT 周期计数器。 */
#define ELECTRODE_DWT_CTRL (*(volatile uint32_t *)0xE0001000u)
#define ELECTRODE_DWT_CYCCNT (*(volatile uint32_t *)0xE0001004u)
#define ELECTRODE_DWT_CYCCNTENA (1u << 0)

static uint8_t electrode_adc_ready;

/**
 * 复位 ADC1 并撤销就绪标记，清除超时操作及残留转换状态。
 *
 * @return 返回 ERROR，由调用方将此次测量标记为失败。
 */
static ErrorStatus ElectrodeAdc_ResetAfterTimeout(void)
{
    ADC_DeInit(ADC1);
    electrode_adc_ready = 0u;
    return ERROR;
}

ErrorStatus ElectrodeAdc_Init(void)
{
    GPIO_InitTypeDef gpio;
    ADC_InitTypeDef adc;
    uint32_t started_ms;

    if (electrode_adc_ready)
    {
        return SUCCESS;
    }

    /* 先预置 PB4/PB3 的低电平，再释放 JTAG 引脚并启用推挽输出，避免上电激励。 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    GPIO_ResetBits(GPIOB, ELECTRODE_PINS);
    AFIO->MAPR = (AFIO->MAPR & ~AFIO_MAPR_SWJ_CFG) | AFIO_MAPR_SWJ_CFG_JTAGDISABLE;
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = ELECTRODE_PINS;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &gpio);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    ELECTRODE_DWT_CTRL |= ELECTRODE_DWT_CYCCNTENA;

    /* PA2 接电极测量电路的模拟采样节点。PCLK2 为 72 MHz 时，ADC 时钟为 12 MHz。 */
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_2;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);

    /* 规则组只配置 PA2，软件启动一次只转换一个样本。 */
    ADC_StructInit(&adc);
    adc.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_Init(ADC1, &adc);
    /* 开路时 PA2 经 47 kΩ 接到 PB4。55.5 周期给 ADC1 采样电容约 4.63 µs 的建立时间。 */
    ADC_RegularChannelConfig(ADC1, ADC_Channel_2, 1u, ADC_SampleTime_55Cycles5);
    ADC_Cmd(ADC1, ENABLE);
    Delay_us(ELECTRODE_ADC_STARTUP_US);

    /* ADC1 先清除旧校准值，再完成新校准。任一标志超时都复位 ADC1。 */
    ADC_ResetCalibration(ADC1);
    started_ms = millis();
    while (ADC_GetResetCalibrationStatus(ADC1) == SET)
    {
        if ((uint32_t)(millis() - started_ms) >= ELECTRODE_ADC_TIMEOUT_MS)
        {
            return ElectrodeAdc_ResetAfterTimeout();
        }
    }
    ADC_StartCalibration(ADC1);
    started_ms = millis();
    while (ADC_GetCalibrationStatus(ADC1) == SET)
    {
        if ((uint32_t)(millis() - started_ms) >= ELECTRODE_ADC_TIMEOUT_MS)
        {
            return ElectrodeAdc_ResetAfterTimeout();
        }
    }

    electrode_adc_ready = 1u;
    return SUCCESS;
}

/**
 * 等待 DWT 从同一脉冲起点计满目标周期数。
 *
 * @param started_cycles 激励开始时的 Cortex-M3 周期计数。
 * @param elapsed_cycles 从激励开始计算的目标周期数。
 * @return 计满返回 SUCCESS，计数器未推进到目标且轮询预算耗尽时返回 ERROR。
 */
static ErrorStatus ElectrodeAdc_WaitCycles(uint32_t started_cycles, uint32_t elapsed_cycles)
{
    uint32_t elapsed = (uint32_t)(ELECTRODE_DWT_CYCCNT - started_cycles);
    uint32_t checks;
    uint32_t remaining;

    if (elapsed >= elapsed_cycles)
    {
        return SUCCESS;
    }

    /* 只按剩余时间分配轮询预算，避免脉冲末尾计数器异常时长时间屏蔽中断。 */
    remaining = elapsed_cycles - elapsed;
    for (checks = 0u; checks < remaining; ++checks)
    {
        if ((uint32_t)(ELECTRODE_DWT_CYCCNT - started_cycles) >= elapsed_cycles)
        {
            return SUCCESS;
        }
    }
    return ERROR;
}

/**
 * 给选定方向施加一个 5 ms 脉冲，在结束前触发 PA2，并读取 ADC1 的完成值。
 *
 * @param high_pin 需要置高的电极驱动引脚，另一引脚维持低电平。
 * @param raw_value 成功时写入 PA2 的 12 位 ADC 码值。
 * @return 脉冲计时及 ADC1 转换均成功时返回 SUCCESS，否则恢复低电平并返回 ERROR。
 */
static ErrorStatus ElectrodeAdc_SamplePulse(uint16_t high_pin, uint16_t *raw_value)
{
    uint32_t cycles_per_us = SystemCoreClock / 1000000u;
    uint32_t pulse_cycles = cycles_per_us * ELECTRODE_PULSE_US;
    uint32_t sample_window_start = pulse_cycles - cycles_per_us * ELECTRODE_SAMPLE_WINDOW_US;
    uint32_t latest_sample_start = pulse_cycles - cycles_per_us * ELECTRODE_MIN_CONVERSION_US;
    uint32_t started_cycles;
    uint32_t primask;
    ErrorStatus pulse_result;
    FlagStatus conversion_done;

    /* 清除旧 EOC。建立 GPIO 上升沿与计时起点后立即恢复中断，允许步进和串口服务。 */
    ADC_ClearFlag(ADC1, ADC_FLAG_EOC);
    primask = __get_PRIMASK();
    __disable_irq();
    GPIOB->BSRR = high_pin;
    started_cycles = ELECTRODE_DWT_CYCCNT;
    __set_PRIMASK(primask);

    /* 等待 DWT 到达脉冲末尾的采样窗口。若计时异常或被中断拖过采样期限，撤销激励并报错。 */
    pulse_result = ElectrodeAdc_WaitCycles(started_cycles, sample_window_start);
    __disable_irq();
    if (pulse_result == SUCCESS &&
        (uint32_t)(ELECTRODE_DWT_CYCCNT - started_cycles) <= latest_sample_start)
    {
        ADC1->CR2 |= ADC_CR2_EXTTRIG | ADC_CR2_SWSTART;
        pulse_result = ElectrodeAdc_WaitCycles(started_cycles, pulse_cycles);
    }
    else
    {
        pulse_result = ERROR;
    }

    /* 脉冲到期即拉低两路。只接受到期时已出现的 EOC，超时后复位 ADC1。 */
    conversion_done = ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC);
    GPIOB->BRR = ELECTRODE_PINS;
    __set_PRIMASK(primask);
    if (pulse_result != SUCCESS || conversion_done != SET)
    {
        return ElectrodeAdc_ResetAfterTimeout();
    }

    *raw_value = ADC_GetConversionValue(ADC1);
    return SUCCESS;
}

/**
 * 按标称 ADC 参考电压将一个 PA2 码值四舍五入为毫伏。
 *
 * @param raw_value PA2 的 12 位 ADC 码值。
 * @return 以标称 3300 mV 为满量程换算的采样电压。
 */
static uint16_t ElectrodeAdc_ToMillivolts(uint16_t raw_value)
{
    return (uint16_t)(((uint32_t)raw_value * ELECTRODE_ADC_REFERENCE_MV +
                       ELECTRODE_ADC_FULL_SCALE / 2u) / ELECTRODE_ADC_FULL_SCALE);
}

ElectrodeResult ElectrodeAdc_Measure(uint16_t *forward_mv, uint16_t *reverse_mv)
{
    uint16_t forward;
    uint16_t reverse;

    if (forward_mv == 0 || reverse_mv == 0 || ElectrodeAdc_Init() != SUCCESS)
    {
        return ELECTRODE_RESULT_ERROR;
    }

    /* 正向 PB4 高、PB3 低，反向 PB4 低、PB3 高。每个方向只采一次电极 A。 */
    if (ElectrodeAdc_SamplePulse(ELECTRODE_PIN_A, &forward) != SUCCESS ||
        ElectrodeAdc_SamplePulse(ELECTRODE_PIN_B, &reverse) != SUCCESS)
    {
        return ELECTRODE_RESULT_ERROR;
    }

    /* 分别输出两个方向的 PA2 电压，供主机对照同一方向的有水和无水实测值。 */
    *forward_mv = ElectrodeAdc_ToMillivolts(forward);
    *reverse_mv = ElectrodeAdc_ToMillivolts(reverse);
    return ELECTRODE_RESULT_OK;
}
