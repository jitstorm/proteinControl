#include <stdint.h>

#include "stm32f10x.h"
#include "reversible_motor.h"
#include "shift_register.h"
#include "shift_register_input.h"
#include "mixer_pwm.h"

#define TEST_CHECK(condition) do { if (!(condition) && (s_failure == 0)) s_failure = __LINE__; } while (0)

static int s_failure;
static uint32_t s_now_ms;
static uint16_t s_pwm_speed;
static uint8_t s_pb1_level;
static uint8_t s_pc5_level;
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

/**
 * 模拟 GPIO 置位并记录 MC 的 PC5 反转与 PB1 使能电平，不连接板上驱动。
 * @param port 目标 GPIO 端口，用于区分 PB1 与 PC5。
 * @param pin 目标引脚编号。
 */
void GPIO_SetBits(GPIO_TypeDef *port, uint16_t pin)
{
    if (port == GPIOB && pin == GPIO_Pin_1) s_pb1_level = 1u;
    if (port == GPIOC && pin == GPIO_Pin_5) s_pc5_level = 1u;
}

/**
 * 模拟 GPIO 清零并记录 MC 的 PC5 反转与 PB1 使能电平。
 * @param port 目标 GPIO 端口，用于区分 PB1 与 PC5。
 * @param pin 目标引脚编号。
 */
void GPIO_ResetBits(GPIO_TypeDef *port, uint16_t pin)
{
    if (port == GPIOB && pin == GPIO_Pin_1) s_pb1_level = 0u;
    if (port == GPIOC && pin == GPIO_Pin_5) s_pc5_level = 0u;
}

/**
 * 返回测试控制的毫秒时钟，用于验证 MC 停止后的 20 ms 死区。
 * @return 测试设定的当前毫秒数。
 */
uint32_t millis(void)
{
    return s_now_ms;
}

/** 模拟现有搅拌 PWM 的安全停止，检查 MC 不会保留 PB0/PB1 输出。 */
void MixerPwm_Stop(void)
{
    s_pwm_speed = 0u;
    s_pb1_level = 0u;
}

/**
 * 模拟现有搅拌 PWM 的固定全速正转输出。
 * @param speed 写入 PB0 的逻辑占空比，单位为千分比。
 */
void MixerPwm_SetSpeed(uint16_t speed)
{
    s_pwm_speed = speed;
    s_pb1_level = speed != 0u;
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

/** 验证 MC 的固定全速正反转互斥，且反转停止后 0x09 接管须等满死区。 */
static void TestMixerMotorDirectionAndDeadtime(void)
{
    s_now_ms = 100u;
    ReversibleMotor_Init();
    TEST_CHECK(ReversibleMotor_StartTimed(5u, REV_MOTOR_FORWARD, 1000u) == 1u);
    TEST_CHECK(s_pwm_speed == 0u && s_pc5_level == 0u && s_pb1_level == 0u);
    ReversibleMotor_Task(20u);
    TEST_CHECK(g_reversible_motors[4].state == REV_MOTOR_FORWARD);
    TEST_CHECK(s_pwm_speed == MIXER_PWM_SPEED_MAX && s_pc5_level == 0u && s_pb1_level == 1u);

    TEST_CHECK(ReversibleMotor_StartTimed(5u, REV_MOTOR_REVERSE, 1000u) == 1u);
    TEST_CHECK(s_pwm_speed == 0u && s_pc5_level == 0u && s_pb1_level == 0u);
    ReversibleMotor_Task(20u);
    TEST_CHECK(g_reversible_motors[4].state == REV_MOTOR_REVERSE);
    TEST_CHECK(s_pwm_speed == 0u && s_pc5_level == 1u && s_pb1_level == 1u);

    TEST_CHECK(ReversibleMotor_PrepareMixerPwm() == 0u);
    TEST_CHECK(g_reversible_motors[4].state == REV_MOTOR_STOPPED);
    TEST_CHECK(s_pwm_speed == 0u && s_pc5_level == 0u && s_pb1_level == 0u);
    s_now_ms += 19u;
    TEST_CHECK(ReversibleMotor_PrepareMixerPwm() == 0u);
    s_now_ms += 1u;
    TEST_CHECK(ReversibleMotor_PrepareMixerPwm() == 1u);
}

/** 运行正反转电机 S13/S14 输入字节映射的回归测试。 */
int main(void)
{
    TestReverseStopsOnlyAtS14();
    TestForwardStopsOnlyAtS13();
    TestMixerMotorDirectionAndDeadtime();
    return s_failure;
}
