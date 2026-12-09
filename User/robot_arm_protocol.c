#include "robot_arm_protocol.h"
#include "robot_arm.h"
#include "robot_arm_driver.h"
#include "time.h"

typedef struct
{
    uint8_t valid;
    uint8_t request_cmd;
    uint8_t axis;
    /* 防止 STOP 或轮询为同一活动请求重复生成最终结果。 */
    uint8_t terminal_produced;
    uint16_t seq;
} RobotArmProtocolActive_t;

#define ROBOT_ARM_PROTOCOL_TX_QUEUE_SIZE 4u

typedef enum
{
    ROBOT_PROTOCOL_TX_ACK = 0,
    ROBOT_PROTOCOL_TX_STATUS
} RobotArmProtocolTxKind_t;

typedef struct
{
    uint8_t raw[PROTOCOL_V2_FRAME_SIZE];
    uint8_t kind;
    uint8_t request_cmd;
    uint16_t seq;
} RobotArmProtocolTxEntry_t;

typedef enum
{
    ROBOT_TERMINAL_NONE = 0,
    /* 已在 MCU RAM 中保存原异步命令的 0x71 终态结果，等待后续 Android 主动查询机制读取。 */
    ROBOT_TERMINAL_PRODUCED
} RobotArmProtocolTerminalState_t;

/** Page 5 的请求生命周期；已受理状态包含等待执行层生成最终终态的短暂间隙。 */
typedef enum
{
    /** 尚无已受理的活动请求，也没有保存过异步终态。 */
    ROBOT_TASK_QUERY_NONE = 0,
    /** 原 CMD/SEQ 已受理但尚未产生终态，不承诺此刻 STEP 脉冲仍在输出。 */
    ROBOT_TASK_QUERY_PENDING = 1,
    /** 原 CMD/SEQ 的终态已保存，具体成功、停止或失败须查询 Page 3。 */
    ROBOT_TASK_QUERY_TERMINAL = 2
} RobotArmProtocolTaskQueryState_t;

typedef struct
{
    /* 最近一次异步动作是否已有可重复读取的终态。 */
    RobotArmProtocolTerminalState_t state;
    /* 产生终态的原异步请求 CMD，不是 STATUS 查询 CMD。 */
    uint8_t request_cmd;
    /* 产生终态的原异步请求 SEQ，用于 Android 匹配等待中的动作。 */
    uint16_t seq;
    /* 原 0x71 EVENT DATA[1] 的终态类型。 */
    uint8_t event_type;
    /* 原 0x71 EVENT DATA[2] 的 RobotArmResult 或错误码。 */
    uint8_t result;
} RobotArmProtocolTerminal_t;

typedef struct
{
    uint8_t valid;
    /* 尚待发送 ACK 的原请求 CMD，不能在动作结束后依赖活动槽位读取。 */
    uint8_t request_cmd;
    uint16_t seq;                                                 
} RobotArmProtocolPendingStopAck_t;

static RobotArmProtocolTx_t s_tx_callback;
static RobotArmProtocolActive_t s_active;
static RobotArmProtocolTerminal_t s_terminal;
static RobotArmProtocolPendingStopAck_t s_pending_stop_ack;
static RobotArmProtocolPendingStopAck_t s_pending_active_ack;
static RobotArmProtocolTxEntry_t s_tx_queue[ROBOT_ARM_PROTOCOL_TX_QUEUE_SIZE];
static uint8_t s_tx_head;
static uint8_t s_tx_tail;
static uint8_t s_tx_count;
static RobotArmProtocolStats_t s_stats;

/** 已通过整包校验、等待按顺序执行的 0x39 Phase。 */
typedef struct
{
    uint8_t active;
    uint16_t run_id;
    uint8_t count;
    uint8_t index;
    int8_t direction[ROBOT_AXIS_COUNT];
    RobotArmPhase_t phase[PROTOCOL_V2_PHASE_BATCH_MAX_PHASES];
} RobotArmProtocolPhaseBatch_t;

static RobotArmProtocolPhaseBatch_t s_phase_batch;
/* 当前 Phase 的 DMA 完成屏障；仅由 0x39 运行期间的 TC 中断写入。 */
static volatile uint8_t s_phase_done_mask;
/* 当前 Phase 的 DMA 均已完成，但零目标轴仍在等待传感器确认或补充找零。 */
static volatile uint8_t s_phase_waiting_completion;
/* 已写入反向 DIR、等待驱动器建立时间的轴掩码。 */
static uint8_t s_phase_direction_wait_mask;
static uint32_t s_phase_direction_ready_at_ms;
static uint8_t s_last_phase_seq_valid;
static uint16_t s_last_phase_seq;

/**
 * 根据相邻绝对目标校验 Batch 运动、XY 终止速度及每根实际轴的方向。
 *
 * 同向连续 Phase 才能避免边界重新换向；若同一轴正负混用，必须在尚未输出 STEP 前拒绝，
 * 不能在运行中依赖 DIR 重写修正；全轴静止没有 DMA 终态；实际运动的 X/Y 必须提供非零终止速度，Z 不能使用零速。
 *
 * @param phase 已完成协议基础校验的 Phase 数组。
 * @param count Phase 条数。
 * @return 每条均可推进且各轴方向固定时返回 1，否则返回 0。
 */
static uint8_t RobotArmProtocol_HasFixedBatchDirections(
    const RobotArmPhase_t *phase, uint8_t count)
{
    int8_t direction[ROBOT_AXIS_COUNT] = {0, 0, 0};
    int32_t current[ROBOT_AXIS_COUNT];
    uint8_t index;
    uint8_t axis;
    int32_t target;
    int64_t delta;
    int8_t next_direction;
    uint8_t moved;

    current[ROBOT_AXIS_X] = RobotArm_GetX();
    current[ROBOT_AXIS_Y] = RobotArm_GetY();
    current[ROBOT_AXIS_Z] = RobotArm_GetZ();
    for (index = 0u; index < count; index++)
    {
        moved = 0u;
        for (axis = 0u; axis < ROBOT_AXIS_COUNT; axis++)
        {
            target = (axis == ROBOT_AXIS_X) ? phase[index].target_x :
                     ((axis == ROBOT_AXIS_Y) ? phase[index].target_y :
                                               phase[index].target_z);
            delta = (int64_t)target - current[axis];
            if (delta == 0)
                continue;
            /* 加速时间为 0 表示本条直接按终止速度匀速运行，不是非法配置。 */
            if ((axis == ROBOT_AXIS_X) && (phase[index].x_terminal_speed == 0u))
                return 0u;
            if ((axis == ROBOT_AXIS_Y) && (phase[index].y_terminal_speed == 0u))
                return 0u;
            if ((axis == ROBOT_AXIS_Z) && (phase[index].z_speed == 0u))
                return 0u;
            moved = 1u;
            next_direction = (delta > 0) ? 1 : -1;
            if ((direction[axis] != 0) && (direction[axis] != next_direction))
            {
                /* 只有已降至 500 steps/s 的 X/Y 才能在 Phase 边界反向；Z 保持拒绝。 */
                if (((axis == ROBOT_AXIS_X) && (phase[index - 1u].x_terminal_speed > 500u)) ||
                    ((axis == ROBOT_AXIS_Y) && (phase[index - 1u].y_terminal_speed > 500u)) ||
                    (axis == ROBOT_AXIS_Z)) return 0u;
            }
            direction[axis] = next_direction;
            current[axis] = target;
        }
        /* 全轴静止没有 DMA 完成事件，无法推进下一条 Phase。 */
        if (!moved)
            return 0u;
    }
    return 1u;
}

/**
 * 根据当前逻辑坐标与本条绝对目标确定 DMA 完成屏障中的 X/Y/Z 轴。
 *
 * @param phase 正在执行的 Phase；未变化的轴不等待完成事件。
 * @return 本条实际运动轴的位掩码。
 */
static uint8_t RobotArmProtocol_GetPhaseAxisMask(const RobotArmPhase_t *phase)
{
    uint8_t mask = 0u; 
    if (phase->target_x != RobotArm_GetX())
        mask |= (uint8_t)(1u << ROBOT_AXIS_X);
    if (phase->target_y != RobotArm_GetY())
        mask |= (uint8_t)(1u << ROBOT_AXIS_Y);
    if (phase->target_z != RobotArm_GetZ())
        mask |= (uint8_t)(1u << ROBOT_AXIS_Z);
    return mask;
}

static void RobotArmProtocol_ClearData(uint8_t *data)
{
    uint8_t index;
    for (index = 0u; index < PROTOCOL_V2_DATA_SIZE; index++)
    {
        data[index] = 0u;
    }
}

static void RobotArmProtocol_FlushTx(void)
{
    RobotArmProtocolTxEntry_t *entry;
    if (s_tx_callback == 0)
    {
        return;
    }
    while (s_tx_count > 0u)
    {
        entry = &s_tx_queue[s_tx_head];
        if (!s_tx_callback(entry->raw, PROTOCOL_V2_FRAME_SIZE))
        {
            return;
        }
        /* 当前回调是阻塞发送；返回成功时 24B 已全部完成 UART 发送。 */
        if (entry->kind == ROBOT_PROTOCOL_TX_STATUS)
        {
            s_stats.status_tx_submit_count++;
            s_stats.status_tx_done_count++;
        }
        s_stats.tx_consumed_count++;
        s_tx_head = (uint8_t)((s_tx_head + 1u) %
                              ROBOT_ARM_PROTOCOL_TX_QUEUE_SIZE);
        s_tx_count--;
    }
}

static uint8_t RobotArmProtocol_Queue(uint8_t cmd,
                                      uint16_t seq,
                                      const uint8_t *data,
                                      RobotArmProtocolTxKind_t kind,
                                      uint8_t request_cmd)
{
    ProtocolV2Frame_t frame;
    uint8_t index;
    RobotArmProtocol_FlushTx();
    if (s_tx_count >= ROBOT_ARM_PROTOCOL_TX_QUEUE_SIZE)
    {
        s_stats.tx_overflow_count++;
        if (kind == ROBOT_PROTOCOL_TX_ACK) s_stats.ack_overflow_count++;
        if (kind == ROBOT_PROTOCOL_TX_STATUS) s_stats.status_overflow_count++;
        return 0u;
    }
    frame.cmd = cmd;
    frame.seq = seq;
    for (index = 0u; index < PROTOCOL_V2_DATA_SIZE; index++)
    {
        frame.data[index] = data[index];
    }
    ProtocolV2_Encode(&frame, s_tx_queue[s_tx_tail].raw);
    s_tx_queue[s_tx_tail].kind = (uint8_t)kind;
    s_tx_queue[s_tx_tail].request_cmd = request_cmd;
    s_tx_queue[s_tx_tail].seq = seq;
    s_tx_tail = (uint8_t)((s_tx_tail + 1u) %
                          ROBOT_ARM_PROTOCOL_TX_QUEUE_SIZE);
    s_tx_count++;
    s_stats.tx_queued_count++;
    return 1u;
}

static uint8_t RobotArmProtocol_SendAck(uint8_t request_cmd,
                                        uint16_t seq,
                                        RobotArmProtocolAck_t ack,
                                        uint8_t result)
{
    uint8_t data[PROTOCOL_V2_DATA_SIZE];
    RobotArmProtocol_ClearData(data);
    data[0] = request_cmd;
    data[1] = (uint8_t)ack;
    data[2] = result;
    if (!RobotArmProtocol_Queue(ROBOT_ARM_CMD_ACK, seq, data,
                                ROBOT_PROTOCOL_TX_ACK, request_cmd))
    {
        return 0u;
    }
    RobotArmProtocol_FlushTx();
    return 1u;
}

static uint8_t RobotArmProtocol_EventFromReason(RobotMoveEndReason_t reason)
{
    switch (reason)
    {
    case ROBOT_MOVE_END_COMPLETED:
        return ROBOT_ARM_EVENT_COMPLETED;
    case ROBOT_MOVE_END_STOPPED:
        return ROBOT_ARM_EVENT_STOPPED;
    case ROBOT_MOVE_END_LIMIT:
        return ROBOT_ARM_EVENT_LIMIT;
    case ROBOT_MOVE_END_INTERLOCK:
        return ROBOT_ARM_EVENT_INTERLOCK;
    case ROBOT_MOVE_END_TIMEOUT:
        return ROBOT_ARM_EVENT_TIMEOUT;
    case ROBOT_MOVE_END_SENSOR:
        return ROBOT_ARM_EVENT_SENSOR_ERROR;
    default:
        return ROBOT_ARM_EVENT_DRIVER_ERROR;
    }
}

static uint8_t RobotArmProtocol_IsHomeCommand(uint8_t cmd)
{
    return ((cmd == ROBOT_ARM_CMD_HOME) ||
            (cmd == ROBOT_ARM_CMD_HOME_AXIS)) ? 1u : 0u;
}

/**
 * 绑定已被 MCU 接受的异步机械臂请求。
 *
 * 记录原始 CMD、SEQ 和目标轴，使最终 0x71 结果始终关联触发该动作的请求；
 * 后续终态只保存在 RAM，不能因 RS485 半双工总线主动占线而直接发送。
 *
 * @param request 已通过协议校验并被执行层接受的原始请求帧。
 * @param axis 单轴动作的 X/Y/Z 轴号；多轴动作使用 0xFF。
 */
static void RobotArmProtocol_BindActive(const ProtocolV2Frame_t *request,
                                        uint8_t axis)
{
    s_active.valid = 1u;
    s_active.request_cmd = request->cmd;
    s_active.seq = request->seq;
    s_active.axis = axis;
    /* 新动作运行时仍保留旧终态，直至本动作产生自己的最终结果。 */
    s_active.terminal_produced = 0u;
}

/**
 * 保存异步机械臂动作的最终 0x71 业务结果。
 *
 * RS485 为 Android 单主机的两线制半双工总线，MCU 在动作结束时主动发送会与
 * Android 正在发送的命令冲突。因此这里仅把原始请求关联的 EVENT 类型和结果
 * 保存到 RAM；0x71 仍表示该异步命令的最终终止结果，等待后续查询机制读取。
 *
 * @param event_type 正常完成、停止、限位或故障等终态类型。
 * @param result 最终 RobotArmResult 或当前错误码。
 */
static void RobotArmProtocol_ProduceTerminal(uint8_t event_type,
                                             uint8_t result)
{
    if (!s_active.valid || s_active.terminal_produced)
    {
        return;
    }
    s_terminal.request_cmd = s_active.request_cmd;
    s_terminal.seq = s_active.seq;
    s_terminal.event_type = event_type;
    s_terminal.result = result;
    s_terminal.state = ROBOT_TERMINAL_PRODUCED;
    s_active.terminal_produced = 1u;
    /* 终态已有独立 RAM 缓存，释放活动槽位后下一动作也不会清除该缓存。 */
    s_active.valid = 0u;
    s_stats.event_produced_count++;
    /* 计数沿用原字段，表示终态已作为 pending 0x71 结果可靠保存，而非已发送。 */
    s_stats.event_queued_count++;
}

static void RobotArmProtocol_RetryStopAck(void)
{
    if (!s_pending_stop_ack.valid)
    {
        return;
    }
    if (RobotArmProtocol_SendAck(ROBOT_ARM_CMD_STOP,
                                 s_pending_stop_ack.seq,
                                 ROBOT_ARM_ACK_ACCEPTED,
                                 ROBOT_ARM_OK))
    {
        s_pending_stop_ack.valid = 0u;
    }
}

/**
 * 重试未成功发出的异步请求 ACK。
 *
 * ACK 是 Android 请求的从机回复；零位移动作可能已经结束并释放活动槽位，因此
 * 重试必须使用请求进入时保留的 CMD/SEQ，不能读取 s_active。
 */
static void RobotArmProtocol_RetryActiveAck(void)
{
    if (!s_pending_active_ack.valid)
    {
        return;
    }
    if (RobotArmProtocol_SendAck(s_pending_active_ack.request_cmd,
                                 s_pending_active_ack.seq,
                                 ROBOT_ARM_ACK_ACCEPTED,
                                 ROBOT_ARM_OK))
    {
        s_pending_active_ack.valid = 0u;
    }
}

static RobotArmResult_t RobotArmProtocol_MoveAxisAbsolute(uint8_t axis,
                                                          int32_t target,
                                                          uint16_t speed)
{
    switch (axis)
    {
    case 0u: return RobotArm_MoveX(target, speed);
    case 1u: return RobotArm_MoveY(target, speed);
    case 2u: return RobotArm_MoveZ(target, speed);
    default: return ROBOT_ARM_ERR_NOT_SUPPORTED;
    }
}

static RobotArmResult_t RobotArmProtocol_MoveAxisRelative(uint8_t axis,
                                                          int32_t delta,
                                                          uint16_t speed)
{
    switch (axis)
    {
    case 0u: return RobotArm_MoveXRelative(delta, speed);
    case 1u: return RobotArm_MoveYRelative(delta, speed);
    case 2u: return RobotArm_MoveZRelative(delta, speed);
    default: return ROBOT_ARM_ERR_NOT_SUPPORTED;
    }
}

/**
 * 根据 Android 指定页码构造 ARM_STATUS 的 0x72 回复。
 *
 * page0～page2 保持既有状态和坐标语义；page3 读取最近一次异步终态缓存；
 * page4 返回 0x39 路径进度；page5 返回原 CMD/SEQ 的受理或终态可查状态。
 * 读取任意页均不会改变执行队列，且仅在收到 STATUS 请求后发送 0x72。
 *
 * @param request 已通过 CRC 校验的 ARM_STATUS 请求；回复帧 SEQ 沿用该查询 SEQ。
 */
static void RobotArmProtocol_SendStatus(const ProtocolV2Frame_t *request)
{
    RobotArmStatus_t status;
    uint8_t data[PROTOCOL_V2_DATA_SIZE];
    uint8_t page = request->data[0];
    /* 每个进入 STATUS 分支的请求都留存计数，便于与构帧和发送完成数对比。 */
    s_stats.status_request_count++;
    RobotArmProtocol_ClearData(data);
    RobotArm_GetStatus(&status);

    if (page == 0u)
    {
        data[0] = 0u;
        data[1] = (uint8_t)status.arm_state;
        data[2] = (uint8_t)status.operation;
        data[3] = (uint8_t)status.error_code;
        data[4] = (uint8_t)status.x_state;
        data[5] = (uint8_t)status.y_state;
        data[6] = (uint8_t)status.z_state;
        data[7] = (uint8_t)((status.x_homed ? 1u : 0u) |
                            (status.y_homed ? 2u : 0u) |
                            (status.z_homed ? 4u : 0u));
        data[8] = (uint8_t)((status.x_valid ? 1u : 0u) |
                            (status.y_valid ? 2u : 0u) |
                            (status.z_valid ? 4u : 0u));
        data[9] = (uint8_t)((status.s1_x_home ? 1u : 0u) |
                            (status.s2_y_home ? 2u : 0u) |
                            (status.s3_z_home ? 4u : 0u));
        data[10] = (uint8_t)status.last_move_end_reason;
        data[11] = (uint8_t)status.home_state;
        data[12] = (uint8_t)status.move_to_state;
        data[13] = (uint8_t)status.safe_move_state;
    }
    else if (page == 1u)
    {
        ProtocolV2_WriteI32LE(&data[0], status.x);
        ProtocolV2_WriteI32LE(&data[4], status.y);
        ProtocolV2_WriteI32LE(&data[8], status.z);
        data[12] = 1u;
    }
    else if (page == 2u)
    {
        ProtocolV2_WriteI32LE(&data[0], status.target_x);
        ProtocolV2_WriteI32LE(&data[4], status.target_y);
        ProtocolV2_WriteI32LE(&data[8], status.target_z);
        data[12] = 2u;
    }
    else if (page == 3u)
    {
        /* 回复帧的 SEQ 属于 STATUS 请求；原动作的 CMD/SEQ 必须从 DATA 读取。 */
        data[0] = 3u;
        data[1] = (s_terminal.state == ROBOT_TERMINAL_PRODUCED) ? 1u : 0u;
        if (data[1] != 0u)
        {
            data[2] = s_terminal.request_cmd;
            ProtocolV2_WriteU16LE(&data[3], s_terminal.seq);
            /* 固定 0x71 表示下列两字节复用原 EVENT 的最终终态语义。 */
            data[5] = ROBOT_ARM_CMD_EVENT;
            data[6] = s_terminal.event_type;
            data[7] = s_terminal.result;
        }
    }
    else if (page == 4u)
    {
        /*
         * 仅报告当前仍在执行的批次：Phase 序号采用上位机可直接显示的 1 起始编号，
         * remaining 包含正在执行的当前 Phase。批次终态、STOP 或尚未受理批次时各字段
         * 保持 0，避免 Android 将上一次已结束路径误认为仍可继续。
         */
        data[0] = 4u;
        data[1] = s_phase_batch.active ? 1u : 0u;
        if (s_phase_batch.active)
        {
            ProtocolV2_WriteU16LE(&data[2], s_phase_batch.run_id);
            data[4] = (uint8_t)(s_phase_batch.index + 1u);
            data[5] = s_phase_batch.count;
            data[6] = (uint8_t)(s_phase_batch.count - s_phase_batch.index);
        }
    }
    else if (page == 5u)
    {
        //  data[0] = 5u;
        // /* 当前受理中的任务优先于旧终态；上位机须按 CMD+SEQ 匹配，避免误认历史结果。 */
        // if (s_active.valid)
        // {
        //     data[1] = (uint8_t)ROBOT_TASK_QUERY_PENDING;
        //     data[2] = s_active.request_cmd;
        //     ProtocolV2_WriteU16LE(&data[3], s_active.seq);
        // }
        // else if (s_terminal.state == ROBOT_TERMINAL_PRODUCED)
        // {
        //     data[1] = (uint8_t)ROBOT_TASK_QUERY_TERMINAL;
        //     data[2] = s_terminal.request_cmd;
        //     ProtocolV2_WriteU16LE(&data[3], s_terminal.seq);
        // }
        // else
        // {
        //     data[1] = (uint8_t)ROBOT_TASK_QUERY_NONE;
        // }
    }
    else
    {
        RobotArmProtocol_SendAck(request->cmd, request->seq,
                                 ROBOT_ARM_ACK_REJECTED,
                                 ROBOT_PROTOCOL_ERR_BAD_PAGE);
        return;
    }
    /* 所有合法 STATUS 页均已填充 DATA，随后统一编码为固定 24B 帧。 */
    s_stats.status_build_count++;
    if (RobotArmProtocol_Queue(ROBOT_ARM_CMD_STATUS_RSP, request->seq, data,    
                               ROBOT_PROTOCOL_TX_STATUS, request->cmd))
    {
        RobotArmProtocol_FlushTx();
    }
    else
    {
        /* 队列满时整帧拒绝，绝不向发送层提交部分 STATUS_RSP。 */
        s_stats.status_tx_reject_count++;
    }
}

/**
 * 初始化 RobotArm V2 命令层及从机回复发送回调。
 *
 * ACK 和 STATUS 仅在 Android 请求后发送；异步终态的 0x71 数据仅保存于 RAM，
 * 不会由本模块主动发送到 RS485。
 *
 * @param tx_callback Android 请求对应回复使用的底层阻塞发送回调。
 */
void RobotArmProtocol_Init(RobotArmProtocolTx_t tx_callback)
{
    s_tx_callback = tx_callback;
    s_active.valid = 0u;
    s_active.request_cmd = 0u;
    s_active.axis = 0xFFu;
    s_active.terminal_produced = 0u;
    s_active.seq = 0u;
    s_terminal.state = ROBOT_TERMINAL_NONE;
    s_terminal.request_cmd = 0u;
    s_terminal.seq = 0u;
    s_terminal.event_type = 0u;
    s_terminal.result = 0u;
    s_pending_stop_ack.valid = 0u;
    s_pending_stop_ack.request_cmd = ROBOT_ARM_CMD_STOP;
    s_pending_stop_ack.seq = 0u;
    s_pending_active_ack.valid = 0u;
    s_pending_active_ack.request_cmd = 0u;
    s_pending_active_ack.seq = 0u;
    s_tx_head = 0u;
    s_tx_tail = 0u;
    s_tx_count = 0u;
    s_phase_batch.active = 0u;
    s_phase_batch.count = 0u;
    s_phase_batch.index = 0u;
    s_phase_batch.direction[ROBOT_AXIS_X] = 0;
    s_phase_batch.direction[ROBOT_AXIS_Y] = 0;
    s_phase_batch.direction[ROBOT_AXIS_Z] = 0;
    s_phase_batch.run_id = 0u;
    s_phase_done_mask = 0u;
    s_phase_waiting_completion = 0u;
    s_phase_direction_wait_mask = 0u;
    s_phase_direction_ready_at_ms = 0u;
    s_last_phase_seq_valid = 0u;
    s_last_phase_seq = 0u;
    /* 裸机工程不依赖 C 运行库，逐项清零可避免编译器为结构体赋值生成 memset。 */
    s_stats.tx_queued_count = 0u;
    s_stats.tx_consumed_count = 0u;
    s_stats.tx_overflow_count = 0u;
    s_stats.ack_overflow_count = 0u;
    s_stats.status_overflow_count = 0u;
    s_stats.status_request_count = 0u;
    s_stats.status_build_count = 0u;
    s_stats.status_tx_submit_count = 0u;
    s_stats.status_tx_done_count = 0u;
    s_stats.status_tx_reject_count = 0u;
    s_stats.event_produced_count = 0u;
    s_stats.event_queued_count = 0u;
    s_stats.event_consumed_count = 0u;
    s_stats.event_retry_count = 0u;
}

/** 分发一帧已经通过 CRC 校验的 RobotArm V2 请求。 */
void RobotArmProtocol_HandleFrame(const ProtocolV2Frame_t *request)
{
    RobotArmResult_t result;
    uint8_t axis = 0xFFu;
    uint8_t ack_queued;
    int32_t value;
    uint16_t speed;
    uint16_t acceleration;

    if (request == 0)
    {
        return;
    }
    if (request->cmd == ROBOT_ARM_CMD_STATUS)
    {
        RobotArmProtocol_SendStatus(request);
        return;
    }
    if (request->cmd == ROBOT_ARM_CMD_STOP)
    {
        RobotArm_Stop();
        /* STOP 必须同时废弃尚未启动的 Phase，禁止下一轮任务继续取队列。 */
        s_phase_batch.active = 0u;
        s_phase_batch.count = 0u;
        s_phase_batch.index = 0u;
        s_phase_done_mask = 0u;
        s_phase_waiting_completion = 0u;
        s_phase_direction_wait_mask = 0u;
        ack_queued = RobotArmProtocol_SendAck(
            request->cmd, request->seq,
            ROBOT_ARM_ACK_ACCEPTED, ROBOT_ARM_OK);
        if (!ack_queued)
        {
            s_pending_stop_ack.valid = 1u;
            s_pending_stop_ack.request_cmd = request->cmd;
            s_pending_stop_ack.seq = request->seq;
        }
        /* 已经产生的终态拥有优先权，STOP 不得再制造第二个 STOPPED。 */
        if (s_active.valid && !s_active.terminal_produced)
        {
            RobotArmProtocol_ProduceTerminal(ROBOT_ARM_EVENT_STOPPED,
                                             ROBOT_ARM_ERR_STOPPED);
        }
        return;
    }
    if (request->cmd == ROBOT_ARM_CMD_CLEAR_ERROR)
    {
        result = RobotArm_ClearError();
        RobotArmProtocol_SendAck(request->cmd, request->seq,
                                 (result == ROBOT_ARM_OK) ?
                                     ROBOT_ARM_ACK_ACCEPTED : ROBOT_ARM_ACK_REJECTED,
                                 (uint8_t)result);
        return;
    }

    if (s_active.valid)
    {
        /* 旧任务的最终 EVENT 被可靠消费前，不允许新动作覆盖其原始 SEQ/CMD。 */
        RobotArmProtocol_SendAck(request->cmd, request->seq,
                                 ROBOT_ARM_ACK_REJECTED,
                                 ROBOT_ARM_ERR_BUSY);
        return;
    }

    switch (request->cmd)
    {
    case ROBOT_ARM_CMD_HOME:
        result = RobotArm_Home();
        break;
    case ROBOT_ARM_CMD_HOME_AXIS:
        axis = request->data[0];
        if (axis > 2u)
        {
            RobotArmProtocol_SendAck(request->cmd, request->seq,
                                     ROBOT_ARM_ACK_REJECTED,
                                     ROBOT_PROTOCOL_ERR_BAD_AXIS);
            return;
        }
        speed = ProtocolV2_ReadU16LE(&request->data[1]);
        /* homeSpeed=0 不得静默回退默认值，避免 Android 的空字段变成实际找零。 */
        if (speed == 0u)
        {
            RobotArmProtocol_SendAck(request->cmd, request->seq,
                                     ROBOT_ARM_ACK_REJECTED,
                                     ROBOT_ARM_ERR_CONFIG);
            return;
        }
        /* D3～D4=0 明确表示使用本轴默认加速度；速度字段仍必须由 Android 提供。 */
        acceleration = ProtocolV2_ReadU16LE(&request->data[3]);
        result = RobotArm_HomeAxisWithSpeedAndAcceleration(
            (RobotAxisId_t)axis, speed, acceleration);
        break;
    case ROBOT_ARM_CMD_MOVE_AXIS_ABS:
        axis = request->data[0];
        if (axis > 2u)
        {
            RobotArmProtocol_SendAck(request->cmd, request->seq,
                                     ROBOT_ARM_ACK_REJECTED,
                                     ROBOT_PROTOCOL_ERR_BAD_AXIS);
            return;
        }
        value = ProtocolV2_ReadI24LE(&request->data[1]);
        speed = ProtocolV2_ReadU16LE(&request->data[4]);
        if (speed == 0u)
        {
            RobotArmProtocol_SendAck(request->cmd, request->seq,
                                     ROBOT_ARM_ACK_REJECTED,
                                     ROBOT_ARM_ERR_CONFIG);
            return;
        }
        result = RobotArmProtocol_MoveAxisAbsolute(axis, value, speed);
        break;
    case ROBOT_ARM_CMD_MOVE_AXIS_REL:
        axis = request->data[0];
        if (axis > 2u)
        {
            RobotArmProtocol_SendAck(request->cmd, request->seq,
                                     ROBOT_ARM_ACK_REJECTED,
                                     ROBOT_PROTOCOL_ERR_BAD_AXIS);
            return;
        }
        value = ProtocolV2_ReadI24LE(&request->data[1]);
        speed = ProtocolV2_ReadU16LE(&request->data[4]);
        if (speed == 0u)
        {
            RobotArmProtocol_SendAck(request->cmd, request->seq,
                                     ROBOT_ARM_ACK_REJECTED,
                                     ROBOT_ARM_ERR_CONFIG);
            return;
        }
        result = RobotArmProtocol_MoveAxisRelative(axis, value, speed);
        break;
    case ROBOT_ARM_CMD_MOVE_TO:
        /* int24 仅压缩线格式，执行层仍用 int32_t；三个 uint16 速度逐轴传到 DMA。 */
        if ((ProtocolV2_ReadU16LE(&request->data[9]) == 0u) ||
            (ProtocolV2_ReadU16LE(&request->data[11]) == 0u) ||
            (ProtocolV2_ReadU16LE(&request->data[13]) == 0u))
        {
            RobotArmProtocol_SendAck(request->cmd, request->seq,
                                     ROBOT_ARM_ACK_REJECTED,
                                     ROBOT_ARM_ERR_CONFIG);
            return;
        }
        if (request->data[15] > (uint8_t)ROBOT_MOVE_MOTION_XYZ_SYNC)
        {
            RobotArmProtocol_SendAck(request->cmd, request->seq,
                                     ROBOT_ARM_ACK_REJECTED,
                                     ROBOT_ARM_ERR_CONFIG);
            return;
        }
        result = RobotArm_MoveToWithSpeedAndMode(
            ProtocolV2_ReadI24LE(&request->data[0]),
            ProtocolV2_ReadI24LE(&request->data[3]),
            ProtocolV2_ReadI24LE(&request->data[6]),
            ProtocolV2_ReadU16LE(&request->data[9]),
            ProtocolV2_ReadU16LE(&request->data[11]),
            ProtocolV2_ReadU16LE(&request->data[13]),
            (RobotMoveMotionMode_t)request->data[15]);
        break;
    case ROBOT_ARM_CMD_MOVE_TO_SAFE:
        /* 0x35 已有安全路径时使用与 0x34 相同的压缩布局和三轴速度。 */
        if ((ProtocolV2_ReadU16LE(&request->data[9]) == 0u) ||
            (ProtocolV2_ReadU16LE(&request->data[11]) == 0u) ||
            (ProtocolV2_ReadU16LE(&request->data[13]) == 0u))
        {
            RobotArmProtocol_SendAck(request->cmd, request->seq,
                                     ROBOT_ARM_ACK_REJECTED,
                                     ROBOT_ARM_ERR_CONFIG);
            return;
        }
        /* SafeMove 的抬 Z、X、Y、最终 Z 是已验证的防撞路径，不能被同步模式绕过。 */
        if (request->data[15] != (uint8_t)ROBOT_MOVE_MOTION_SEQUENTIAL)
        {
            RobotArmProtocol_SendAck(request->cmd, request->seq,
                                     ROBOT_ARM_ACK_REJECTED,
                                     ROBOT_ARM_ERR_CONFIG);
            return;
        }
        result = RobotArm_MoveToSafeWithSpeed(
            ProtocolV2_ReadI24LE(&request->data[0]),
            ProtocolV2_ReadI24LE(&request->data[3]),
            ProtocolV2_ReadI24LE(&request->data[6]),
            ProtocolV2_ReadU16LE(&request->data[9]),
            ProtocolV2_ReadU16LE(&request->data[11]),
            ProtocolV2_ReadU16LE(&request->data[13]));
        break;
    default:
        RobotArmProtocol_SendAck(request->cmd, request->seq,
                                 ROBOT_ARM_ACK_REJECTED,
                                 ROBOT_PROTOCOL_ERR_BAD_CMD);
        return;
    }

    ack_queued = RobotArmProtocol_SendAck(
        request->cmd, request->seq,
        (result == ROBOT_ARM_OK) ?
            ROBOT_ARM_ACK_ACCEPTED : ROBOT_ARM_ACK_REJECTED,
        (uint8_t)result);
    if (result == ROBOT_ARM_OK)
    {
        RobotArmProtocol_BindActive(request, axis);
        if (!ack_queued)
        {
            s_pending_active_ack.valid = 1u;
            s_pending_active_ack.request_cmd = request->cmd;
            s_pending_active_ack.seq = request->seq;
        }
        if (RobotArm_IsBusy())
        {
            return;
        }
        /* 零位移任务的 ACK 仍是请求响应；原 SEQ 的完成 0x71 结果只保存到 RAM。 */
        RobotArmProtocol_ProduceTerminal(
            RobotArmProtocol_IsHomeCommand(request->cmd) ?
                ROBOT_ARM_EVENT_HOME_COMPLETED : ROBOT_ARM_EVENT_COMPLETED,
            ROBOT_ARM_OK);
    }
}

/**
 * 校验、原子保存并启动一批 0x39 Phase。
 *
 * 变长帧的长度、尾字节和 CRC 已在 ProtocolV2 完成；本层只在 16 条 Phase 全部
 * 解码并通过基础语义校验后才写入执行队列，避免坏包造成部分机械动作。
 */
void RobotArmProtocol_HandlePhaseBatch(const ProtocolV2PhaseBatchFrame_t *request)
{
    uint8_t count;
    uint8_t index;
    uint16_t expected_length;
    uint16_t offset;
    RobotArmPhase_t decoded[PROTOCOL_V2_PHASE_BATCH_MAX_PHASES];
    ProtocolV2Frame_t active_request;
    RobotArmResult_t result;
    uint8_t ack_queued;
    if (request == 0)
    {
        return;
    }
    if (s_last_phase_seq_valid && request->seq == s_last_phase_seq)
    {
        RobotArmProtocol_SendAck(ROBOT_ARM_CMD_PHASE_BATCH, request->seq,
                                 ROBOT_ARM_ACK_ACCEPTED, ROBOT_ARM_OK);
        return;
    }
    if (s_active.valid || s_phase_batch.active)
    {
        RobotArmProtocol_SendAck(ROBOT_ARM_CMD_PHASE_BATCH, request->seq,
                                 ROBOT_ARM_ACK_REJECTED, ROBOT_ARM_ERR_BUSY);
        return;
    }
    if (request->length < PROTOCOL_V2_PHASE_BATCH_HEADER_SIZE)
    {
        RobotArmProtocol_SendAck(ROBOT_ARM_CMD_PHASE_BATCH, request->seq,
                                 ROBOT_ARM_ACK_REJECTED, ROBOT_ARM_ERR_CONFIG);
        return;
    }
    count = request->payload[2];
    expected_length = (uint16_t)(PROTOCOL_V2_PHASE_BATCH_HEADER_SIZE +
        (uint16_t)count * PROTOCOL_V2_PHASE_SIZE);
    if ((count == 0u) || (count > PROTOCOL_V2_PHASE_BATCH_MAX_PHASES) ||
        (request->payload[3] != 0u) || (request->length != expected_length))
    {
        RobotArmProtocol_SendAck(ROBOT_ARM_CMD_PHASE_BATCH, request->seq,
                                 ROBOT_ARM_ACK_REJECTED, ROBOT_ARM_ERR_CONFIG);
        return;
    }
    for (index = 0u; index < count; index++)
    {
        offset = (uint16_t)(PROTOCOL_V2_PHASE_BATCH_HEADER_SIZE +
                            (uint16_t)index * PROTOCOL_V2_PHASE_SIZE);
        decoded[index].target_x = ProtocolV2_ReadI24LE(&request->payload[offset]);
        decoded[index].target_y = ProtocolV2_ReadI24LE(&request->payload[offset + 3u]);
        decoded[index].target_z = ProtocolV2_ReadI24LE(&request->payload[offset + 6u]);
        decoded[index].x_terminal_speed = ProtocolV2_ReadU16LE(&request->payload[offset + 9u]);
        /* 线上字段以 10ms 为单位；执行层仍统一使用毫秒，避免改变既有 DMA 加速度公式。 */
        decoded[index].x_acceleration_time_ms =
            (uint32_t)ProtocolV2_ReadU16LE(&request->payload[offset + 11u]) * 10u;
        decoded[index].y_terminal_speed = ProtocolV2_ReadU16LE(&request->payload[offset + 13u]);
        decoded[index].y_acceleration_time_ms =
            (uint32_t)ProtocolV2_ReadU16LE(&request->payload[offset + 15u]) * 10u;
        decoded[index].z_speed = ProtocolV2_ReadU16LE(&request->payload[offset + 17u]);
        if ((decoded[index].x_terminal_speed > 50000u ||
             decoded[index].y_terminal_speed > 50000u))
        {
            RobotArmProtocol_SendAck(ROBOT_ARM_CMD_PHASE_BATCH, request->seq,
                                     ROBOT_ARM_ACK_REJECTED, ROBOT_ARM_ERR_CONFIG);
            return;
        }
    }
    if (!RobotArmProtocol_HasFixedBatchDirections(decoded, count))
    {
        RobotArmProtocol_SendAck(ROBOT_ARM_CMD_PHASE_BATCH, request->seq,
                                 ROBOT_ARM_ACK_REJECTED, ROBOT_ARM_ERR_CONFIG);
        return;
    }
    /*
     * 0x39 在线上不再携带起始速度。每根轴的首个动作从安全起步频率开始；
     * 后续真正参与运动的 Phase 自动继承该轴上一条的终止速度。静止条目不改变
     * 缓存，避免 X/Y 在中间仅执行 Z 轴动作后意外退回低速。
     */
    {
        int32_t previous_x = RobotArm_GetX();
        int32_t previous_y = RobotArm_GetY();
        uint16_t previous_x_terminal_speed = 0u;
        uint16_t previous_y_terminal_speed = 0u;
        for (index = 0u; index < count; index++)
        {
            decoded[index].x_start_speed = 0u;
            decoded[index].y_start_speed = 0u;
            if (decoded[index].target_x != previous_x)
            {
                decoded[index].x_start_speed = previous_x_terminal_speed;
                previous_x_terminal_speed = decoded[index].x_terminal_speed;
                previous_x = decoded[index].target_x;
            }
            if (decoded[index].target_y != previous_y)
            {
                decoded[index].y_start_speed = previous_y_terminal_speed;
                previous_y_terminal_speed = decoded[index].y_terminal_speed;
                previous_y = decoded[index].target_y;
            }
        }
    }
    s_phase_batch.run_id = ProtocolV2_ReadU16LE(&request->payload[0]);
    s_phase_batch.count = count;
    s_phase_batch.index = 0u;
    s_phase_batch.direction[ROBOT_AXIS_X] = (decoded[0].target_x > RobotArm_GetX()) ? 1 : ((decoded[0].target_x < RobotArm_GetX()) ? -1 : 0);
    s_phase_batch.direction[ROBOT_AXIS_Y] = (decoded[0].target_y > RobotArm_GetY()) ? 1 : ((decoded[0].target_y < RobotArm_GetY()) ? -1 : 0);
    s_phase_batch.direction[ROBOT_AXIS_Z] = (decoded[0].target_z > RobotArm_GetZ()) ? 1 : ((decoded[0].target_z < RobotArm_GetZ()) ? -1 : 0);
    for (index = 0u; index < count; index++)
    {
        s_phase_batch.phase[index] = decoded[index];
    }
    s_phase_batch.active = 1u;
    s_phase_done_mask = 0u;
    s_phase_waiting_completion = 0u;
    /* 先完整保存 Batch 再启动首条，避免极短 Phase 在屏障就绪前进入 TC。 */
    result = RobotArm_StartPhase(&s_phase_batch.phase[0]);
    if (result != ROBOT_ARM_OK)
    {
        s_phase_batch.active = 0u;
        RobotArmProtocol_SendAck(ROBOT_ARM_CMD_PHASE_BATCH, request->seq,
                                 ROBOT_ARM_ACK_REJECTED, (uint8_t)result);
        return;
    }
    active_request.cmd = ROBOT_ARM_CMD_PHASE_BATCH;
    active_request.seq = request->seq;
    ack_queued = RobotArmProtocol_SendAck(active_request.cmd, active_request.seq,
                                          ROBOT_ARM_ACK_ACCEPTED, ROBOT_ARM_OK);
    RobotArmProtocol_BindActive(&active_request, 0xFFu);
    if (!ack_queued)
    {
        s_pending_active_ack.valid = 1u;
        s_pending_active_ack.request_cmd = active_request.cmd;
        s_pending_active_ack.seq = active_request.seq;
    }
    s_last_phase_seq_valid = 1u;
    s_last_phase_seq = request->seq;
}

/**
 * 校验并启动 0x40 的 XYZ 独立错峰移动。
 *
 * 基础 19 字节之外为可选 TLV 扩展；当前固件不解释扩展，但完整 TLV 必须边界正确。
 * 未识别的非关键 TAG 被跳过，TAG 高位为 1 的未知关键扩展会拒绝，避免调用方以为
 * MCU 已执行它不支持的安全语义。
 *
 * @param request 已通过单字节 LEN、尾字节和 CRC 校验的原始请求。
 */
void RobotArmProtocol_HandleDelayedMove(const ProtocolV2DelayedMoveFrame_t *request)
{
    uint8_t offset;
    uint8_t tag;
    uint8_t value_length;
    RobotArmResult_t result;
    ProtocolV2Frame_t active_request;
    uint8_t ack_queued;

    if (request == 0)
    {
        return;
    }
    if (s_active.valid)
    {
        RobotArmProtocol_SendAck(ROBOT_ARM_CMD_MOVE_TO_DELAYED, request->seq,
                                 ROBOT_ARM_ACK_REJECTED, ROBOT_ARM_ERR_BUSY);
        return;
    }
    if ((request->length < PROTOCOL_V2_DELAYED_MOVE_MIN_PAYLOAD) ||
        (request->payload[15] != 0u))
    {
        RobotArmProtocol_SendAck(ROBOT_ARM_CMD_MOVE_TO_DELAYED, request->seq,
                                 ROBOT_ARM_ACK_REJECTED, ROBOT_ARM_ERR_CONFIG);
        return;
    }
    offset = PROTOCOL_V2_DELAYED_MOVE_MIN_PAYLOAD;
    while (offset < request->length)
    {
        if ((uint16_t)offset + 2u > request->length)
        {
            RobotArmProtocol_SendAck(ROBOT_ARM_CMD_MOVE_TO_DELAYED, request->seq,
                                     ROBOT_ARM_ACK_REJECTED, ROBOT_ARM_ERR_CONFIG);
            return;
        }
        tag = request->payload[offset++];
        value_length = request->payload[offset++];
        if ((tag == 0u) || ((uint16_t)offset + value_length > request->length) ||
            ((tag & 0x80u) != 0u))
        {
            RobotArmProtocol_SendAck(ROBOT_ARM_CMD_MOVE_TO_DELAYED, request->seq,
                                     ROBOT_ARM_ACK_REJECTED, ROBOT_ARM_ERR_CONFIG);
            return;
        }
        offset = (uint8_t)(offset + value_length);
    }
    if ((ProtocolV2_ReadU16LE(&request->payload[9]) == 0u) ||
        (ProtocolV2_ReadU16LE(&request->payload[11]) == 0u) ||
        (ProtocolV2_ReadU16LE(&request->payload[13]) == 0u))
    {
        RobotArmProtocol_SendAck(ROBOT_ARM_CMD_MOVE_TO_DELAYED, request->seq,
                                 ROBOT_ARM_ACK_REJECTED, ROBOT_ARM_ERR_CONFIG);
        return;
    }
    result = RobotArm_MoveToWithDelayedStart(
        ProtocolV2_ReadI24LE(&request->payload[0]),
        ProtocolV2_ReadI24LE(&request->payload[3]),
        ProtocolV2_ReadI24LE(&request->payload[6]),
        ProtocolV2_ReadU16LE(&request->payload[9]),
        ProtocolV2_ReadU16LE(&request->payload[11]),
        ProtocolV2_ReadU16LE(&request->payload[13]),
        request->payload[16], request->payload[17], request->payload[18]);
    active_request.cmd = ROBOT_ARM_CMD_MOVE_TO_DELAYED;
    active_request.seq = request->seq;
    ack_queued = RobotArmProtocol_SendAck(active_request.cmd, active_request.seq,
                                          (result == ROBOT_ARM_OK) ?
                                              ROBOT_ARM_ACK_ACCEPTED : ROBOT_ARM_ACK_REJECTED,
                                          (uint8_t)result);
    if (result != ROBOT_ARM_OK)
    {
        return;
    }
    RobotArmProtocol_BindActive(&active_request, 0xFFu);
    if (!ack_queued)
    {
        s_pending_active_ack.valid = 1u;
        s_pending_active_ack.request_cmd = active_request.cmd;
        s_pending_active_ack.seq = active_request.seq;
    }
    if (!RobotArm_IsBusy())
    {
        RobotArmProtocol_ProduceTerminal(ROBOT_ARM_EVENT_COMPLETED, ROBOT_ARM_OK);
    }
}

/**
 * 轮询异步机械臂操作并保存真正的完成或失败终态。
 *
 * 仅在执行层已停止且能确认正常完成或 ERROR 后生成 pending 0x71 结果；
 * 此函数不发送串口，避免在 Android 没有请求时占用半双工 RS485 总线。
 */
static void RobotArmProtocol_AdvanceCompletedPhase(uint8_t completed_mask);

void RobotArmProtocol_Task(void)
{
    RobotArmStatus_t status;
    uint8_t event_type;
    uint8_t result;

    RobotArmProtocol_FlushTx();
    RobotArmProtocol_RetryStopAck();
    RobotArmProtocol_RetryActiveAck();
    /* 反向边界故意让 RobotArm 暂时 IDLE；到期前不能把它误判为中间 Phase 异常。 */
    if (s_phase_batch.active && (s_phase_direction_wait_mask != 0u))
    {
        if ((int32_t)(millis() - s_phase_direction_ready_at_ms) < 0) return;
        s_phase_direction_wait_mask = 0u;
        if (RobotArm_StartPhase(&s_phase_batch.phase[s_phase_batch.index]) != ROBOT_ARM_OK)
        {
            RobotArm_Stop();
            s_phase_batch.active = 0u;
            RobotArmProtocol_ProduceTerminal(ROBOT_ARM_EVENT_DRIVER_ERROR,
                                             ROBOT_ARM_ERR_DRIVER);
        }
        else
        {
            /* 延迟仅用于 DIR 建立；到期后仍通过既有状态机真正启动 DMA。 */
            RobotArm_Task();
        }
        return;
    }
    if (!s_active.valid || s_active.terminal_produced || RobotArm_IsBusy())
    {
        return;
    }
    RobotArm_GetStatus(&status);
    if (s_phase_batch.active)
    {
        if (status.arm_state == ROBOT_ARM_ERROR)
        {
            s_phase_batch.active = 0u;
            s_phase_waiting_completion = 0u;
            RobotArmProtocol_ProduceTerminal(
                RobotArmProtocol_EventFromReason(status.last_move_end_reason),
                (uint8_t)status.error_code);
            return;
        }
        if ((status.arm_state == ROBOT_ARM_IDLE) &&
            (status.last_move_end_reason == ROBOT_MOVE_END_COMPLETED))
        {
            /* 零目标轴的补充找零可晚于 DMA TC 完成；真实零点确认后才推进下一条。 */
            if (s_phase_waiting_completion)
            {
                RobotArmProtocol_AdvanceCompletedPhase(s_phase_done_mask);
                return;
            }
            if (s_phase_batch.index >= s_phase_batch.count)
            {
                s_phase_batch.active = 0u;
                RobotArmProtocol_ProduceTerminal(ROBOT_ARM_EVENT_COMPLETED,
                                                 ROBOT_ARM_OK);
                return;
            }
            /* 未经过当前 Phase 全轴 DMA 屏障就空闲，仍属于异常，不能误报完成。 */
            s_phase_batch.active = 0u;
            RobotArmProtocol_ProduceTerminal(ROBOT_ARM_EVENT_DRIVER_ERROR,
                                             ROBOT_ARM_ERR_DRIVER);
        }
        return;
    }
    if (status.arm_state == ROBOT_ARM_ERROR)
    {
        result = (uint8_t)status.error_code;
        event_type = RobotArmProtocol_IsHomeCommand(s_active.request_cmd) ?
                         ROBOT_ARM_EVENT_HOME_FAILED :
                         RobotArmProtocol_EventFromReason(status.last_move_end_reason);
    }
    else if ((status.arm_state == ROBOT_ARM_IDLE) &&
             (status.last_move_end_reason == ROBOT_MOVE_END_COMPLETED))
    {
        result = ROBOT_ARM_OK;
        event_type = RobotArmProtocol_IsHomeCommand(s_active.request_cmd) ?
                         ROBOT_ARM_EVENT_HOME_COMPLETED :
                         ROBOT_ARM_EVENT_COMPLETED;
    }
    else
    {
        return;
    }
    RobotArmProtocol_ProduceTerminal(event_type, result);
}

/**
 * 在最后一个参与轴的 DMA TC 收尾后检查当前 Phase 屏障，并在实际完成后续启下一条。
 *
 * TC 中断已使对应 STEP 停在低电平并停用本 chunk 的 DMA；X/Y 同向续条保留 TIM 时基。
 * 此处先让既有 RobotArm 校验完成步数；若零目标还需传感器确认，则由主循环在
 * 真正完成后续启，避免把补充找零期间的中间 Phase 误判为驱动故障。
 *
 * @param axis 刚刚完成当前 Phase 最后一个 DMA chunk 的机械轴。
 */
void RobotArmProtocol_OnPhaseAxisDmaCompleted(RobotAxisId_t axis)
{
    uint8_t expected_mask;
    RobotArmStatus_t status;

    if (!s_phase_batch.active || axis >= ROBOT_AXIS_COUNT ||
        s_phase_batch.index >= s_phase_batch.count)
    {
        return;
    }
    expected_mask = RobotArmProtocol_GetPhaseAxisMask(
        &s_phase_batch.phase[s_phase_batch.index]);
    s_phase_done_mask |= (uint8_t)(1u << axis);
    if ((s_phase_done_mask & expected_mask) != expected_mask)
    {
        return;
    }

    /* 锁存全轴 DMA 屏障；零目标补充找零结束时逻辑坐标已变化，不能重新计算参与轴。 */
    s_phase_waiting_completion = 1u;
    RobotArm_Task();
    RobotArm_GetStatus(&status);
    if ((status.arm_state != ROBOT_ARM_IDLE) ||
        (status.last_move_end_reason != ROBOT_MOVE_END_COMPLETED))
    {
        return;
    }

    RobotArmProtocol_AdvanceCompletedPhase(s_phase_done_mask);
}

/**
 * 在当前 Phase 的 DMA 与零位确认均完成后，停止不再参与的轴并续启下一条。
 *
 * 普通 Phase 从最后一个 DMA TC 调用，保持同向时基连续；零目标补充找零则从主循环
 * 调用。仅在当前动作真实进入 IDLE 且完成步数和传感器条件满足后调用。
 *
 * @param completed_mask 本条实际完成 DMA 的轴掩码；不能在坐标提交后重新推算。
 */
static void RobotArmProtocol_AdvanceCompletedPhase(uint8_t completed_mask)
{
    uint8_t next_mask;
    uint8_t index;
    RobotArmResult_t result;

    s_phase_batch.index++;
    s_phase_done_mask = 0u;
    s_phase_waiting_completion = 0u;
    s_phase_direction_wait_mask = 0u;
    if (s_phase_batch.index >= s_phase_batch.count)
    {
        /* 最后一条不再需要连续时基，逐轴完全关闭 DMA/Timer，避免空转占用硬件资源。 */
        for (index = 0u; index < ROBOT_AXIS_COUNT; index++)
        {
            if ((completed_mask & (uint8_t)(1u << index)) != 0u)
            {
                RobotArmDriver_Stop((RobotAxisId_t)index);
            }
        }
        return;
    }

    /* 已完成但下一条不再参与的轴不能保留空转时基；仍参与的 X/Y 将直接续装 DMA。 */
    next_mask = RobotArmProtocol_GetPhaseAxisMask(
        &s_phase_batch.phase[s_phase_batch.index]);
    for (index = 0u; index < ROBOT_AXIS_COUNT; index++)
    {
        if (((completed_mask & (uint8_t)(1u << index)) != 0u) &&
            ((next_mask & (uint8_t)(1u << index)) == 0u))
        {
            RobotArmDriver_Stop((RobotAxisId_t)index);
        }
    }
  

    /* 反向轴不继承上一条高速：在 STEP 已停低后写 DIR，交给主循环满 1ms 再起步。 */
    for (index = ROBOT_AXIS_X; index <= ROBOT_AXIS_Y; index++)
    {
        int32_t current = (index == ROBOT_AXIS_X) ? RobotArm_GetX() : RobotArm_GetY();
        int32_t target = (index == ROBOT_AXIS_X) ?
            s_phase_batch.phase[s_phase_batch.index].target_x :
            s_phase_batch.phase[s_phase_batch.index].target_y;
        int8_t next_direction = (target > current) ? 1 : ((target < current) ? -1 : 0);
        if ((next_direction != 0) && (s_phase_batch.direction[index] != 0) &&
            (next_direction != s_phase_batch.direction[index]))
        {
            if (!RobotArmDriver_PreparePhaseDirection((RobotAxisId_t)index, next_direction))
            {
                RobotArm_Stop(); s_phase_batch.active = 0u;
                RobotArmProtocol_ProduceTerminal(ROBOT_ARM_EVENT_DRIVER_ERROR, ROBOT_ARM_ERR_DRIVER);
                return;
            }
            if (index == ROBOT_AXIS_X) s_phase_batch.phase[s_phase_batch.index].x_start_speed = 0u;
            else s_phase_batch.phase[s_phase_batch.index].y_start_speed = 0u;
            s_phase_direction_wait_mask |= (uint8_t)(1u << index);
        }
        if (next_direction != 0) s_phase_batch.direction[index] = next_direction;
    }
    if (s_phase_direction_wait_mask != 0u)
    {
        s_phase_direction_ready_at_ms = millis() + 1u;
        return;
    }

    result = RobotArm_StartPhase(&s_phase_batch.phase[s_phase_batch.index]);
    if (result != ROBOT_ARM_OK)
    {
        /* 续启失败即为 Batch 故障：立即停轴、废弃后续条目并保留原 CMD/SEQ 的终态。 */
        RobotArm_Stop();
        s_phase_batch.active = 0u;
        RobotArmProtocol_ProduceTerminal(ROBOT_ARM_EVENT_DRIVER_ERROR,
                                         (uint8_t)result);
        return;
    }
    /* 直接执行本条 XYZ_START；不等待下一轮 main loop。 */
    RobotArm_Task();
}

/** 查询发送队列是否至少能可靠保存一个命令可能产生的 ACK。 */
uint8_t RobotArmProtocol_CanAcceptRequest(void)
{
    RobotArmProtocol_FlushTx();
    if (s_pending_stop_ack.valid || s_pending_active_ack.valid)
    {
        return 0u;
    }
    return (s_tx_count <= (ROBOT_ARM_PROTOCOL_TX_QUEUE_SIZE - 2u)) ? 1u : 0u;
}

/** 获取发送队列和异步事件生命周期统计。 */
void RobotArmProtocol_GetStats(RobotArmProtocolStats_t *stats)
{
    if (stats != 0)
    {
        *stats = s_stats;
    }
}
