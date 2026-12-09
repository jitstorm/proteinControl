#include "reversible_motor.h"
#include "stm32f10x.h"
#include "shift_register.h"
#include "shift_register_input.h"
#include "mixer_pwm.h"
#include "time.h"

#define REVERSIBLE_MOTOR_SENSOR_DEBOUNCE_MS 30u

typedef enum
{
    REV_MOTOR_BACKEND_595 = 0,
    REV_MOTOR_BACKEND_GPIO
} ReversibleMotorBackend;

typedef struct
{
    ReversibleMotorBackend backend;
    GPIO_TypeDef *in1_port;
    uint16_t in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t in2_pin;
    GPIO_TypeDef *enable_port;
    uint16_t enable_pin;
} ReversibleMotorHardware;

static const ReversibleMotorHardware g_reversible_motor_hardware[REVERSIBLE_MOTOR_COUNT] =
{
    {REV_MOTOR_BACKEND_595, 0, 0u, 0, 0u, 0, 0u},
    {REV_MOTOR_BACKEND_595, 0, 0u, 0, 0u, 0, 0u},
    {REV_MOTOR_BACKEND_GPIO, GPIOC, GPIO_Pin_14, GPIOC, GPIO_Pin_15, GPIOC, GPIO_Pin_0},
    {REV_MOTOR_BACKEND_GPIO, GPIOC, GPIO_Pin_1, GPIOC, GPIO_Pin_2, GPIOC, GPIO_Pin_3},
    /* MC 的 PB0/PB1 由 MixerPwm 独占；PC5 仅在反转时输出高电平。 */
    {REV_MOTOR_BACKEND_GPIO, GPIOB, GPIO_Pin_0, GPIOC, GPIO_Pin_5, GPIOB, GPIO_Pin_1}
};

ReversibleMotorRuntime g_reversible_motors[REVERSIBLE_MOTOR_COUNT];
volatile uint32_t g_reversible_motor_error_count = 0u;
volatile uint8_t g_reversible_motor_last_error = 0u;
/** MC 的 PC5 反转输出最近一次关闭时刻，单位毫秒，来自 TIM2 时基。 */
static uint32_t s_mc_reverse_stop_ms = 0u;
/** 反转停机后尚须检查 20 ms 死区，防止 0x09 立即重新驱动 PB0。 */
static uint8_t s_mc_reverse_cooldown = 0u;



static uint8_t ReversibleMotor_IsValidId(uint8_t motor_id)
{
    return (motor_id >= 1u && motor_id <= REVERSIBLE_MOTOR_COUNT) ? 1u : 0u;
}

static uint8_t ReversibleMotor_IsDirection(ReversibleMotorState state)
{
    return (state == REV_MOTOR_FORWARD || state == REV_MOTOR_REVERSE) ? 1u : 0u;
}

static ReversibleMotorRunMode ReversibleMotor_GetRunMode(uint32_t duration_ms,
                                                         uint8_t sensor_enabled)
{
    if (sensor_enabled)
    {
        return REV_MOTOR_RUN_SENSOR;
    }
    return (duration_ms > 0u) ? REV_MOTOR_RUN_TIMED : REV_MOTOR_RUN_IMMEDIATE;
}

static const ReversibleMotorHardware *ReversibleMotor_GetHardware(uint8_t motor_id)
{
    return &g_reversible_motor_hardware[motor_id - 1u];
}

/**
 * 切换指定电机的驱动使能；MC 正转复用 PB0 全占空比 PWM，反转使能 PB1。
 * @param motor_id 正反转电机编号，范围为 1～5。
 * @param enable 非零表示使能，零表示关闭驱动；MC 会先清零 PB0 PWM。
 */
static void ReversibleMotor_HardwareEnable(uint8_t motor_id, uint8_t enable)
{
    const ReversibleMotorHardware *hardware = ReversibleMotor_GetHardware(motor_id);

    if (motor_id == 5u)
    {
        if (!enable)
        {
            /* 先撤掉 PB0 PWM 和 PB1 ENC，再允许 PC5 改变方向。 */
            MixerPwm_Stop();
        }
        else if (g_reversible_motors[4].pending_direction == REV_MOTOR_FORWARD ||
                 g_reversible_motors[4].state == REV_MOTOR_FORWARD)
        { 
            /* 正转复用现有 PB0 PWM；第 5 路定时由正反转状态机负责。 */
            MixerPwm_SetSpeed(MIXER_PWM_SPEED_MAX);
        }
        else
        {
            /* 反转仅驱动 PC5，PB0 保持 0% PWM，PB1 使能。 */
            GPIO_SetBits(GPIOB, GPIO_Pin_1);
        }
        return;
    }

    if (hardware->backend == REV_MOTOR_BACKEND_GPIO)
    {
        if (enable)
        {
            GPIO_SetBits(hardware->enable_port, hardware->enable_pin);
        }
        else
        {
            GPIO_ResetBits(hardware->enable_port, hardware->enable_pin);
        }
    }
}

/**
 * 设置方向输入；MC 的 PB0 只能由 TIM3_CH3 驱动，此处仅切换 PC5。
 * @param motor_id 正反转电机编号，范围为 1～5。
 * @param direction 正转、反转或停止状态；MC 的换向调用须先关闭 PB1。
 */
static void ReversibleMotor_HardwareSetDirection(uint8_t motor_id,
                                                 ReversibleMotorState direction)
{
    const ReversibleMotorHardware *hardware = ReversibleMotor_GetHardware(motor_id);
    uint8_t bit_offset;
    uint8_t direction_mask;

    if (motor_id == 5u)
    {
        /* PB0 始终由 TIM3_CH3 管理，严禁在此改成 GPIO 或与 PC5 同时置高。 */
        GPIO_ResetBits(GPIOC, GPIO_Pin_5);
        if (direction == REV_MOTOR_REVERSE)
        {
            GPIO_SetBits(GPIOC, GPIO_Pin_5);
        }
        return;
    }

    if (hardware->backend == REV_MOTOR_BACKEND_595)
    {
        bit_offset = (uint8_t)((motor_id - 1u) * 2u);
        direction_mask = (uint8_t)(0x03u << bit_offset);
        /* 先清除两个方向位，再仅置位一个方向位，保证不会出现 11。 */
        HC595Data[1] &= (uint8_t)~direction_mask;
        if (direction == REV_MOTOR_FORWARD)
        {
            HC595Data[1] |= (uint8_t)(1u << bit_offset);
        }
        else if (direction == REV_MOTOR_REVERSE)
        {
            HC595Data[1] |= (uint8_t)(1u << (bit_offset + 1u));
        }
        ShiftRegister_WriteAll(HC595Data);
        return;
    }

    /* GPIO 后端先同时关闭方向输入，再输出唯一有效方向。 */
    GPIO_ResetBits(hardware->in1_port, hardware->in1_pin);
    GPIO_ResetBits(hardware->in2_port, hardware->in2_pin);
    if (direction == REV_MOTOR_FORWARD)
    {
        GPIO_SetBits(hardware->in1_port, hardware->in1_pin);
    }
    else if (direction == REV_MOTOR_REVERSE)
    {
        GPIO_SetBits(hardware->in2_port, hardware->in2_pin);
    }
}

/**
 * 先关闭指定电机的使能，再清除方向输出；MC 反转停机还会记录换向时刻。
 * @param motor_id 正反转电机编号，范围为 1～5。
 */
static void ReversibleMotor_HardwareStop(uint8_t motor_id)
{
    if (motor_id == 5u && g_reversible_motors[4].state == REV_MOTOR_REVERSE)
    {
        s_mc_reverse_stop_ms = millis();
        s_mc_reverse_cooldown = 1u;
    }                                                                                                                                                                           
    /* 停止 GPIO 电机时必须先关闭 EN，避免切换方向时仍驱动电机。 */
    ReversibleMotor_HardwareEnable(motor_id, 0u);
    ReversibleMotor_HardwareSetDirection(motor_id, REV_MOTOR_STOPPED);
}

/** 初始化第 3、4 路 GPIO 与 MC 的 PC5；PB0/PB1 已由 MixerPwm 初始化。 */
static void ReversibleMotor_InitGpioHardware(void)
{
    GPIO_InitTypeDef gpio;
    uint8_t index;
    const ReversibleMotorHardware *hardware;

    RCC_LSEConfig(RCC_LSE_OFF);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC, ENABLE);

    for (index = 2u; index < REVERSIBLE_MOTOR_COUNT; index++)
    {
        hardware = &g_reversible_motor_hardware[index];
        if (index == 4u)
        {
            /* PB0/PB1 已由 MixerPwm 初始化；这里只初始化 MC 反转输入 PC5。 */
            GPIO_ResetBits(GPIOC, GPIO_Pin_5);
            gpio.GPIO_Pin = GPIO_Pin_5;
            gpio.GPIO_Speed = GPIO_Speed_50MHz;
            gpio.GPIO_Mode = GPIO_Mode_Out_PP;
            GPIO_Init(GPIOC, &gpio);
            continue;
        }
        /* 上电配置顺序固定为先预置并初始化 EN 为低，再初始化方向引脚。 */
        GPIO_ResetBits(hardware->enable_port, hardware->enable_pin);
        gpio.GPIO_Pin = hardware->enable_pin;
        gpio.GPIO_Speed = GPIO_Speed_50MHz;
        gpio.GPIO_Mode = GPIO_Mode_Out_PP;
        GPIO_Init(hardware->enable_port, &gpio);
        GPIO_ResetBits(hardware->enable_port, hardware->enable_pin);

        GPIO_ResetBits(hardware->in1_port, hardware->in1_pin);
        GPIO_ResetBits(hardware->in2_port, hardware->in2_pin);
        gpio.GPIO_Pin = hardware->in1_pin;
        GPIO_Init(hardware->in1_port, &gpio);
        gpio.GPIO_Pin = hardware->in2_pin;
        GPIO_Init(hardware->in2_port, &gpio);
    }
}

static void ReversibleMotor_ClearTask(ReversibleMotorRuntime *motor,
                                      ReversibleMotorStopReason reason)
{
    motor->direction = REV_MOTOR_STOPPED;
    motor->run_mode = REV_MOTOR_RUN_STOPPED;
    motor->pending_state = REV_MOTOR_STOPPED;
    motor->pending_direction = REV_MOTOR_STOPPED;
    motor->pending_start = 0u;
    motor->sensor_enabled = 0u;
    motor->sensor_id = 0u;
    motor->sensor_level = 0u;
    motor->sensor_stable_ms = 0u;
    motor->duration_ms = 0u;
    motor->remaining_ms = 0u;
    motor->direction_dead_time_ms = 0u;
    motor->stop_reason = reason;
}

/**
 * 按串口输入快照的编号判断正反转电机任务是否到达目标传感器值。
 *
 * CMD=0x01 的 DATA1 对应 S1~S8，DATA2 对应 S9~S16；采样层已对
 * 74HC165 原始输入取反，此处不能再次倒序字节，否则会误读其他传感器并提前停机。
 *
 * @param motor 当前电机任务，包含从 1 开始的传感器编号和目标逻辑值。
 * @return 目标传感器的逻辑值相符时返回 1，否则返回 0。
 */
static uint8_t ReversibleMotor_IsSensorTriggered(const ReversibleMotorRuntime *motor)
{
    uint8_t sensor_index = (uint8_t)((motor->sensor_id - 1u) / 8u);
    uint8_t sensor_mask = (uint8_t)(1u << ((motor->sensor_id - 1u) % 8u));
    uint8_t sensor_level;

    sensor_level = (inputData[sensor_index] & sensor_mask) ? 1u : 0u;
    return (sensor_level == motor->sensor_level) ? 1u : 0u;
}

/**
 * 关闭指定正反转电机输出并保存传感器任务终态。
 *
 * 必须先记录触发、超时或人工停止，再清理传感器绑定；否则机构回弹后无法判断动作结果。
 *
 * @param motor_id 正反转电机编号，范围为 1～5。
 * @param reason 触发停机的原因，决定本次传感器任务是否成功。
 */
static void ReversibleMotor_Stop(uint8_t motor_id, ReversibleMotorStopReason reason)
{
    ReversibleMotorRuntime *motor = &g_reversible_motors[motor_id - 1u];

    /* 先锁存 0x0B 的终态，再清理传感器绑定；机构回弹不会抹掉触发证据。 */
    if (motor->sensor_task_status == REV_SENSOR_TASK_RUNNING)
    {
        if (reason == REV_STOP_SENSOR)
        {
            motor->sensor_task_status = REV_SENSOR_TASK_TRIGGERED;
        }
        else if (reason == REV_STOP_TIMEOUT)
        { 
            motor->sensor_task_status = REV_SENSOR_TASK_TIMEOUT;
        }
        else
        {
            motor->sensor_task_status = REV_SENSOR_TASK_INTERRUPTED;
        }
    }
    ReversibleMotor_HardwareStop(motor_id);
    motor->state = REV_MOTOR_STOPPED;
    ReversibleMotor_ClearTask(motor, reason);
}

/**
 * 为指定电机安装新的立即、定时或传感器任务，并处理换向死区。
 *
 * 合法的传感器任务从受理时刷新对应电机的旧完成记录，避免上位机误认上次结果。
 *
 * @param motor_id 正反转电机编号，范围为 1～5。
 * @param direction 本次真实输出方向。
 * @param duration_ms 运行上限，单位毫秒；立即运行模式为 0。
 * @param sensor_enabled 是否在目标传感器稳定触发时停机。
 * @param sensor_id 从 1 开始的 74HC165 输入编号；非传感器任务为 0。
 * @param sensor_level 目标输入逻辑值，0 或 1。
 * @return 参数合法且任务已安装时返回 1，否则返回 0。
 */
static uint8_t ReversibleMotor_ConfigureStart(uint8_t motor_id,
                                              ReversibleMotorState direction,
                                              uint32_t duration_ms,
                                              uint8_t sensor_enabled,
                                              uint8_t sensor_id,
                                              uint8_t sensor_level)
{
    ReversibleMotorRuntime *motor;

    if (!ReversibleMotor_IsValidId(motor_id) || !ReversibleMotor_IsDirection(direction))
    {
        return 0u;
    }

    motor = &g_reversible_motors[motor_id - 1u];
    if (motor_id == 5u)
    {
        /* MC 接管 PB0/PB1 前先撤掉 0x09 的 PWM 定时任务；任一方向均先等 20 ms。 */
        MixerPwm_Stop();
    }
    ReversibleMotor_ClearTask(motor, REV_STOP_REPLACED);
    /* 新命令仅刷新对应电机；0x0B 从受理起覆盖旧结果，避免把上次触发当作本次完成。 */
    motor->sensor_task_direction = sensor_enabled ? direction : REV_MOTOR_STOPPED;
    motor->sensor_task_status = sensor_enabled ? REV_SENSOR_TASK_RUNNING : REV_SENSOR_TASK_NONE;
    motor->pending_state = direction;
    motor->pending_direction = direction;
    motor->pending_start = 1u;
    motor->sensor_enabled = sensor_enabled;
    motor->sensor_id = sensor_id;
    motor->sensor_level = sensor_level;
    motor->duration_ms = duration_ms;
    motor->remaining_ms = duration_ms;

    if (motor_id == 5u || motor->state == REV_MOTOR_DEADTIME ||
        (ReversibleMotor_IsDirection(motor->state) && motor->state != direction))
    {
        /* 任务覆盖或反向切换均重新执行完整死区，期间不扣减定时剩余时间。 */
        ReversibleMotor_HardwareStop(motor_id);
        motor->state = REV_MOTOR_DEADTIME;
        motor->run_mode = REV_MOTOR_RUN_DEADTIME;
        motor->direction_dead_time_ms = REVERSIBLE_MOTOR_DEADTIME_MS;
        return 1u;
    }

    ReversibleMotor_HardwareSetDirection(motor_id, direction);
    ReversibleMotor_HardwareEnable(motor_id, 1u);
    motor->state = direction;
    motor->direction = direction;
    motor->run_mode = ReversibleMotor_GetRunMode(duration_ms, sensor_enabled);
    motor->pending_start = 0u;
    motor->pending_state = REV_MOTOR_STOPPED;
    motor->pending_direction = REV_MOTOR_STOPPED;
    motor->stop_reason = REV_STOP_NONE;
    return 1u;
}

/**
 * 初始化五路正反转电机的状态与输出。
 *
 * 调用前须先完成 MixerPwm_Init；第 5 路 MC 复用其 PB0 PWM 和 PB1 ENC，
 * 初始化后 PC5、PB0 PWM 与 PB1 ENC 均关闭，避免上电误转。
 */
void ReversibleMotor_Init(void)
{
    uint8_t index;

    ReversibleMotor_InitGpioHardware();
    s_mc_reverse_cooldown = 0u;
    for (index = 0u; index < REVERSIBLE_MOTOR_COUNT; index++)
    {
        g_reversible_motors[index].state = REV_MOTOR_STOPPED;
        ReversibleMotor_ClearTask(&g_reversible_motors[index], REV_STOP_NONE);
        g_reversible_motors[index].sensor_task_direction = REV_MOTOR_STOPPED;
        g_reversible_motors[index].sensor_task_status = REV_SENSOR_TASK_NONE;
        ReversibleMotor_HardwareStop((uint8_t)(index + 1u));
    }
}

/**
 * 0x09 搅拌 PWM 接管 MC 前停止第 5 路，并等待反转后的换向死区。
 *
 * @return PC5 已关闭且反转停止满 20 ms 时返回 1，否则返回 0。
 */
uint8_t ReversibleMotor_PrepareMixerPwm(void)
{
    if (g_reversible_motors[4].state != REV_MOTOR_STOPPED)
    {
        ReversibleMotor_Stop(5u, REV_STOP_REPLACED);
    }
    if (s_mc_reverse_cooldown != 0u)
    {
        if ((uint32_t)(millis() - s_mc_reverse_stop_ms) < REVERSIBLE_MOTOR_DEADTIME_MS)
        {
            return 0u;
        }
        s_mc_reverse_cooldown = 0u;
    }
    return 1u;
}

/**
 * 设置指定电机的安全方向输出；MC 必须沿用状态机的换向死区。
 * @param motor_id 正反转电机编号，范围为 1～5。
 * @param direction 目标方向或停止状态。
 * @return 编号和方向合法且请求已受理时返回 1，否则返回 0。
 */
uint8_t ReversibleMotor_SetOutput(uint8_t motor_id, ReversibleMotorState direction)
{
    if (!ReversibleMotor_IsValidId(motor_id) ||
        (direction != REV_MOTOR_STOPPED && !ReversibleMotor_IsDirection(direction)))
    {
        return 0u;
    }

    if (motor_id == 5u)
    {
        /* PB0 由 TIM3_CH3 输出，直接写方向引脚会绕过 20 ms 死区。 */
        return ReversibleMotor_Immediate(motor_id, (uint8_t)direction);
    }

    if (direction == REV_MOTOR_STOPPED)
    {
        ReversibleMotor_HardwareStop(motor_id);
    }
    else
    {
        ReversibleMotor_HardwareSetDirection(motor_id, direction);
        ReversibleMotor_HardwareEnable(motor_id, 1u);
    }
    return 1u;
}

/** 立即停止、正转或反转指定电机，并取消原有任务。 */
uint8_t ReversibleMotor_Immediate(uint8_t motor_id, uint8_t action)
{
    if (!ReversibleMotor_IsValidId(motor_id) || action > 2u)
    {
        return 0u;
    }
    if (action == 0u)
    {
        ReversibleMotor_Stop(motor_id, REV_STOP_NONE);
        return 1u;
    }
    return ReversibleMotor_ConfigureStart(motor_id,
                                          (action == 1u) ? REV_MOTOR_FORWARD : REV_MOTOR_REVERSE,
                                          0u, 0u, 0u, 0u);
}

/** 按指定方向启动定时任务，换向死区结束后才开始计时。 */
uint8_t ReversibleMotor_StartTimed(uint8_t motor_id, ReversibleMotorState direction,
                                   uint32_t duration_ms)
{
    if (duration_ms == 0u)
    {
        return 0u;
    }
    return ReversibleMotor_ConfigureStart(motor_id, direction, duration_ms, 0u, 0u, 0u);
}

/** 按指定方向启动传感器或超时停止任务。 */
uint8_t ReversibleMotor_StartSensorTimed(uint8_t motor_id, ReversibleMotorState direction,
                                         uint8_t sensor_id, uint8_t sensor_level,
                                         uint32_t timeout_ms)
{
    if (sensor_id < 1u || sensor_id > SHIFT_REGISTER_INPUT_CHANNEL_COUNT ||
        sensor_level > 1u || timeout_ms == 0u)
    {
        return 0u;
    }
    return ReversibleMotor_ConfigureStart(motor_id, direction, timeout_ms,
                                          1u, sensor_id, sensor_level);
}

/** 推进换向死区、传感器防抖和定时任务。 */
void ReversibleMotor_Task(uint32_t elapsed_ms)
{
    uint8_t index;
    ReversibleMotorRuntime *motor;

    if (elapsed_ms == 0u)
    {
        return;
    }

    for (index = 0u; index < REVERSIBLE_MOTOR_COUNT; index++)
    {
        motor = &g_reversible_motors[index];
        if (motor->state == REV_MOTOR_DEADTIME)
        {
            if (elapsed_ms < motor->direction_dead_time_ms)
            {
                motor->direction_dead_time_ms -= elapsed_ms;
                continue;
            }

            /* 定时运行不能使用停止动作，时间从新方向真正输出后开始计算。 */
            motor->direction_dead_time_ms = 0u;
            ReversibleMotor_HardwareSetDirection((uint8_t)(index + 1u), motor->pending_direction);
            ReversibleMotor_HardwareEnable((uint8_t)(index + 1u), 1u);
            motor->state = motor->pending_direction;
            motor->direction = motor->pending_direction;
            motor->run_mode = ReversibleMotor_GetRunMode(motor->duration_ms,
                                                         motor->sensor_enabled);
            motor->pending_state = REV_MOTOR_STOPPED;
            motor->pending_direction = REV_MOTOR_STOPPED;
            motor->pending_start = 0u;
            motor->stop_reason = REV_STOP_NONE;
            continue;
        }

        if (!ReversibleMotor_IsDirection(motor->state))
        {
            continue;
        }

        if (motor->sensor_enabled)
        {
            if (ReversibleMotor_IsSensorTriggered(motor))
            {
                motor->sensor_stable_ms = (uint16_t)(motor->sensor_stable_ms + elapsed_ms);
                if (motor->sensor_stable_ms >= REVERSIBLE_MOTOR_SENSOR_DEBOUNCE_MS)
                {
                    ReversibleMotor_Stop((uint8_t)(index + 1u), REV_STOP_SENSOR);
                    continue;
                }
            }
            else
            {
                motor->sensor_stable_ms = 0u;
            }
        }

        if (motor->remaining_ms > 0u && elapsed_ms >= motor->remaining_ms)
        {
            ReversibleMotor_Stop((uint8_t)(index + 1u), REV_STOP_TIMEOUT);
        }
        else if (motor->remaining_ms > 0u)
        {
            motor->remaining_ms -= elapsed_ms;
        }
    }
}

/** 记录协议参数错误，供调试和日志读取。 */
void ReversibleMotor_RecordError(uint8_t error_code)
{
    g_reversible_motor_error_count++;
    g_reversible_motor_last_error = error_code;
}
