#ifndef __REVERSIBLE_MOTOR_H
#define __REVERSIBLE_MOTOR_H

#include <stdint.h>

#define REVERSIBLE_MOTOR_COUNT 5u
#define REVERSIBLE_MOTOR_DEADTIME_MS 20u

/** 正反转电机的当前运行状态。 */
typedef enum
{
    REV_MOTOR_STOPPED = 0,
    REV_MOTOR_FORWARD,
    REV_MOTOR_REVERSE,
    REV_MOTOR_DEADTIME
} ReversibleMotorState;

/** 正反转电机最近一次停止或任务覆盖原因。 */
typedef enum
{
    REV_STOP_NONE = 0,
    REV_STOP_TIMEOUT,
    REV_STOP_SENSOR,
    REV_STOP_REPLACED,
    REV_STOP_PARAM_ERROR
} ReversibleMotorStopReason;

/** CMD=0x0B 传感器任务的锁存结果，供上位机在机构回弹后查询。 */
typedef enum
{
    /** 当前电机尚未接受过传感器任务，或已被其他运行命令清除。 */
    REV_SENSOR_TASK_NONE = 0,
    /** 传感器任务仍在运行，包括换向死区等待。 */
    REV_SENSOR_TASK_RUNNING,
    /** 目标传感器稳定达到指定逻辑值，电机已停止。 */
    REV_SENSOR_TASK_TRIGGERED,
    /** 未等到目标传感器，超时后电机已停止。 */
    REV_SENSOR_TASK_TIMEOUT,
    /** 任务被停止或其他命令覆盖，不能作为传感器到位成功。 */
    REV_SENSOR_TASK_INTERRUPTED
} ReversibleMotorSensorTaskStatus;

/** 正反转电机任务类型，用于区分立即、定时、传感器和换向等待状态。 */
typedef enum
{
    REV_MOTOR_RUN_STOPPED = 0,
    REV_MOTOR_RUN_IMMEDIATE,
    REV_MOTOR_RUN_TIMED,
    REV_MOTOR_RUN_SENSOR,
    REV_MOTOR_RUN_DEADTIME
} ReversibleMotorRunMode;

/** 五路正反转电机共用的运行时状态；第 5 路 MC 与搅拌 PWM 共用 PB0/PB1。 */
typedef struct
{
    /** 当前实际输出状态；换向死区期间为 REV_MOTOR_DEADTIME。 */
    ReversibleMotorState state;
    /** 最近一次实际输出方向，供运行与停机诊断使用。 */
    ReversibleMotorState direction;
    /** 当前任务类型，用于区分立即、定时、传感器及死区等待。 */
    ReversibleMotorRunMode run_mode;
    /** 死区结束后将切换到的实际状态。 */
    ReversibleMotorState pending_state;
    /** 死区结束后将输出的方向。 */
    ReversibleMotorState pending_direction;
    /** 本次任务配置的总运行上限，单位毫秒；立即任务为零。 */
    uint32_t duration_ms;
    /** 从实际开始驱动后递减的剩余时间，单位毫秒。 */
    uint32_t remaining_ms;
    /** 非零表示同时等待 74HC165 目标传感器稳定触发。 */
    uint8_t sensor_enabled;
    /** 74HC165 输入编号，从 1 开始；未配置时为零。 */
    uint8_t sensor_id;
    /** 传感器目标逻辑电平，仅允许零或一。 */
    uint8_t sensor_level;
    /** 目标电平连续稳定时长，单位毫秒，用于防抖。 */
    uint16_t sensor_stable_ms;
    /** 非零表示仍在死区内，尚未真正使能电机。 */
    uint8_t pending_start;
    /** 换向前尚需等待的断电时间，单位毫秒。 */
    uint32_t direction_dead_time_ms;
    /** 最近一次任务停止或被覆盖的原因。 */
    ReversibleMotorStopReason stop_reason;
    /** 最近一次 0x0B 任务的方向；停机后保留，供 0x0E 核对。 */
    ReversibleMotorState sensor_task_direction;
    /** 最近一次 0x0B 任务的锁存结果，不依赖回弹后的当前传感器电平。 */
    ReversibleMotorSensorTaskStatus sensor_task_status;
} ReversibleMotorRuntime;

typedef ReversibleMotorRuntime ReversibleMotorControl;

extern ReversibleMotorRuntime g_reversible_motors[REVERSIBLE_MOTOR_COUNT];
extern volatile uint32_t g_reversible_motor_error_count;
extern volatile uint8_t g_reversible_motor_last_error;

/**
 * 初始化五路正反转电机并关闭所有输出。
 *
 * 第 5 路 MC 复用 PB0 PWM 与 PB1 ENC，必须在 MixerPwm_Init 后调用；
 * PC5 反转输出在初始化期间保持低电平。
 */
void ReversibleMotor_Init(void);
/**
 * 停止第 5 路 MC 任务，并检查从 PC5 反转切回 PB0 PWM 所需的 20 ms 死区。
 *
 * 供现有 0x09 搅拌调速命令在实际写入 PWM 前调用；停止请求可直接执行。
 * @return 已安全停止且可启动 PB0 PWM 时返回 1；死区未结束时返回 0。
 */
uint8_t ReversibleMotor_PrepareMixerPwm(void);
/** 设置指定电机的安全方向输出，禁止两个方向输入同时为高。 */
uint8_t ReversibleMotor_SetOutput(uint8_t motor_id, ReversibleMotorState direction);
/** 立即停止、正转或反转指定电机，并取消原有任务。 */
uint8_t ReversibleMotor_Immediate(uint8_t motor_id, uint8_t action);
/** 按指定方向启动定时任务，换向死区结束后才开始计时。 */
uint8_t ReversibleMotor_StartTimed(uint8_t motor_id, ReversibleMotorState direction,
                                   uint32_t duration_ms);
/** 按指定方向启动传感器或超时停止任务。 */
uint8_t ReversibleMotor_StartSensorTimed(uint8_t motor_id, ReversibleMotorState direction,
                                         uint8_t sensor_id, uint8_t sensor_level,
                                         uint32_t timeout_ms);
/** 推进换向死区、传感器防抖和定时任务。 */
void ReversibleMotor_Task(uint32_t elapsed_ms);
/** 记录协议参数错误，供调试和日志读取。 */
void ReversibleMotor_RecordError(uint8_t error_code);

#endif
