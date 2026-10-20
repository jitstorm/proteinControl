#include <stdint.h>

#include "stm32f10x.h"
#include "reversible_motor.h"
#include "shift_register.h"
#include "shift_register_input.h"

#define TEST_CHECK(condition) do { if (!(condition) && (s_failure == 0)) s_failure = __LINE__; } while (0)

static int s_failure;
uint8_t HC595Data[SHIFT_REGISTER_COUNT];
uint8_t inputData[SHIFT_REGISTER_INPUT_COUNT];

/** 为逻辑测试屏蔽 74HC595 实际写入，保留电机状态机的调用路径。 */
void ShiftRegister_WriteAll(uint8_t *data)
{
    (void)data;
}

/** 为逻辑测试屏蔽 GPIO 初始化；测试不连接实际电机驱动器。 */
void GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *config)
{
    (void)port;
    (void)config;
}

/** 为逻辑测试屏蔽 GPIO 置位；是否停机由运行状态验证。 */
void GPIO_SetBits(GPIO_TypeDef *port, uint16_t pin)
{
    (void)port;
    (void)pin;
}

/** 为逻辑测试屏蔽 GPIO 清零；不操作板上输出。 */
void GPIO_ResetBits(GPIO_TypeDef *port, uint16_t pin)
{
    (void)port;
    (void)pin;
}

/** 为逻辑测试屏蔽低速晶振配置。 */
void RCC_LSEConfig(uint8_t state)
{
    (void)state;
}

/** 为逻辑测试屏蔽 GPIO 外设时钟配置。 */
void RCC_APB2PeriphClockCmd(uint32_t peripheral, FunctionalState state)
{
    (void)peripheral;
    (void)state;
}

/**
 * 验证反转等待 S14=1 时，S6 的同一位变化不会误停，S14 稳定后才停机。
 *
 * 这覆盖 74HC165 两个输入字节被错误倒序后导致的提前停机问题。
 */
static void TestReverseStopsOnlyAtS14(void)
{
    inputData[0] = 0x20u;
    inputData[1] = 0u;
    ReversibleMotor_Init();

    TEST_CHECK(ReversibleMotor_StartSensorTimed(4u, REV_MOTOR_REVERSE,
                                                14u, 1u, 2000u) == 1u);
    ReversibleMotor_Task(30u);
    TEST_CHECK(g_reversible_motors[3].state == REV_MOTOR_REVERSE);

    inputData[1] = 0x20u;
    ReversibleMotor_Task(29u);
    TEST_CHECK(g_reversible_motors[3].state == REV_MOTOR_REVERSE);
    ReversibleMotor_Task(1u);
    TEST_CHECK(g_reversible_motors[3].state == REV_MOTOR_STOPPED);
    TEST_CHECK(g_reversible_motors[3].stop_reason == REV_STOP_SENSOR);
}

/** 验证正转等待 S13=0 时，第一字节的同一位为零不会代替 S13 触发停机。 */
static void TestForwardStopsOnlyAtS13(void)
{
    inputData[0] = 0u;
    inputData[1] = 0x10u;
    ReversibleMotor_Init();

    TEST_CHECK(ReversibleMotor_StartSensorTimed(4u, REV_MOTOR_FORWARD,
                                                13u, 0u, 2000u) == 1u);
    ReversibleMotor_Task(30u);
    TEST_CHECK(g_reversible_motors[3].state == REV_MOTOR_FORWARD);

    inputData[1] = 0u;
    ReversibleMotor_Task(30u);
    TEST_CHECK(g_reversible_motors[3].state == REV_MOTOR_STOPPED);
    TEST_CHECK(g_reversible_motors[3].stop_reason == REV_STOP_SENSOR);
}

/** 运行正反转电机 S13/S14 输入字节映射的回归测试。 */
int main(void)
{
    TestReverseStopsOnlyAtS14();
    TestForwardStopsOnlyAtS13();
    return s_failure;
}
