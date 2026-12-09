# RobotArm V2 通信协议合同

本文档是 Android 与 STM32 RobotArm 模块之间的 V2 协议合同。Android 端不需要读取 MCU 源码即可完成编码、解码、请求跟踪和错误处理。

## 1. 串口与字节序

| 项目 | 固定值 |
|---|---|---|
| 物理接口 | USART1 RS485，半双工 |
| 波特率 | 115200 baud |
| 数据格式 | 8 data bits、1 stop bit、无校验、无硬件流控（8N1） |
| V2 帧长 | 除 `0x39`、`0x40` 变长请求外固定 24 字节 |
| 多字节整数 | Little Endian |
| 有符号坐标/步数 | `int32`，二进制补码 |
| 速度 | `uint32`，单位为 steps/s；0 表示使用对应轴默认速度 |

除本合同明确允许的值外，Android 发送端必须把所有保留字节置 0。

## 2. 固定 24B 帧格式

| 字节偏移 | 长度 | 名称 | 定义 |
|---:|---:|---|---|
| 0 | 1 | HEAD | 固定 `0xAA` |
| 1 | 1 | V2_MARK | 固定 `0xFE` |
| 2 | 1 | CMD | 命令或响应类型 |
| 3 | 2 | SEQ | 16 位无符号序号，Little Endian：`SEQ_L, SEQ_H` |
| 5 | 16 | DATA | `DATA[0]`～`DATA[15]` |
| 21 | 1 | TAIL | 固定 `0x55` |
| 22 | 2 | CRC16 | Little Endian：`CRC_L, CRC_H` |

线格式：

```text
AA FE CMD SEQ_L SEQ_H D0 D1 ... D15 55 CRC_L CRC_H
```

固定 24B 帧没有可变长度字段，也不允许省略末尾为 0 的 DATA 字节。`0x40` 的单字节 LEN 线格式在后文单独定义，不能按本节固定长度编码。

## 3. CRC16-CCITT-FALSE

| 参数 | 值 |
|---|---:|
| Width | 16 |
| Poly | `0x1021` |
| Init | `0xFFFF` |
| RefIn | false |
| RefOut | false |
| XorOut | `0x0000` |
| Check (`"123456789"`) | `0x29B1` |

CRC 覆盖帧偏移 0～21，共 22 字节，即从 `0xAA` 开始并包含偏移 21 的 `0x55`。CRC 本身不参与计算。计算结果按 Little Endian 放入偏移 22、23。

参考伪代码：

```text
crc = 0xFFFF
for byte in frame[0..21]:
    crc ^= byte << 8
    repeat 8 times:
        if crc & 0x8000:
            crc = (crc << 1) ^ 0x1021
        else:
            crc = crc << 1
        crc &= 0xFFFF
frame[22] = crc & 0xFF
frame[23] = (crc >> 8) & 0xFF
```

## 4. SEQ 语义

- SEQ 是 Android 分配的 16 位请求标识，范围 `0..65535`，允许从 `65535` 自然回绕到 `0`。
- MCU 不生成新的业务 SEQ；ACK 使用原请求 SEQ，STATUS_RSP 使用 STATUS 查询 SEQ；page3、page5 的 DATA 中另行携带原异步请求的 CMD/SEQ。
- Android 应以 `CMD + SEQ` 匹配 ACK；读取 page3 时必须使用 DATA 中的原 CMD/SEQ 匹配异步请求。
- MCU 当前没有“按 SEQ 去重并重放旧响应”的机制。Android 不得把超时重发视为幂等操作；重复发送运动请求可能被当作新的请求或返回 BUSY。
- 同一时刻建议只保留一个未完成的异步运动/Home 请求。ACK 丢失或无法匹配时，可查询 `0x38 page5` 核对原 CMD/SEQ 是否已受理或已有终态；最终仍须读取 `0x38 page3` 的同一 CMD/SEQ 终态。
- STATUS 可以在任务执行期间查询；STOP 可以在任务执行期间发送。

## 5. CMD 总表

### 5.1 Android → MCU

| CMD | 数值 | 名称 | 响应方式 |
|---|---:|---|---|
| ARM_HOME | `0x30` | 三轴 HomeAll | ACK，终态通过 page3 查询 |
| ARM_HOME_AXIS | `0x31` | 单轴 Home | ACK，终态通过 page3 查询 |
| ARM_MOVE_AXIS_ABS | `0x32` | 单轴绝对位置运动 | ACK，终态通过 page3 查询 |
| ARM_MOVE_AXIS_REL | `0x33` | 单轴相对步数运动 | ACK，终态通过 page3 查询 |
| ARM_MOVE_TO | `0x34` | 默认 XYZ 顺序运动；可选关节同步 | ACK，终态通过 page3 查询 |
| ARM_MOVE_TO_SAFE | `0x35` | 带 Safe Z 的 XYZ 顺序运动 | ACK，终态通过 page3 查询 |
| ARM_STOP | `0x36` | 停止当前 RobotArm 任务 | STOP 自身 ACK；原任务终态通过 page3 查询 |
| ARM_CLEAR_ERROR | `0x37` | 清除管理层 ERROR | 仅 ACK |
| ARM_STATUS | `0x38` | 查询状态页 | 仅 STATUS_RSP，不额外发送 ACK |
| ARM_PHASE_BATCH | `0x39` | XY 分段变速批量绝对目标移动 | ACK，终态通过 page3 查询 |
| ARM_MOVE_TO_DELAYED | `0x40` | XYZ 独立错峰绝对移动 | ACK，终态通过 page3 查询 |

### 5.2 MCU → Android

| CMD | 数值 | 名称 |
|---|---:|---|
| ARM_ACK | `0x70` | 请求接受/拒绝响应 |
| ARM_EVENT | `0x71` | page3 复用的异步终态语义标识；MCU 不主动发送 |
| ARM_STATUS_RSP | `0x72` | STATUS 分页响应 |

## 6. axis 枚举

| 值 | 轴 |
|---:|---|
| `0x00` | X |
| `0x01` | Y |
| `0x02` | Z |
| `0xFF` | 无单一轴；用于 HomeAll、MoveTo、MoveToSafe 等组合任务的 EVENT axis 字段 |

请求中的 axis 只允许 `0x00..0x02`；Android 不得在请求中发送 `0xFF`。

## 7. 请求 DATA[16]

### 7.1 ARM_HOME (`0x30`)

| DATA 字节 | 定义 |
|---|---|
| D0～D15 | 保留，必须为 0 |

按 Z → Y → X 顺序执行 HomeAll。当前生产固件尚未标定时会因配置禁用而拒绝，详见 `ROBOT_ARM_ERR_CONFIG`。

### 7.2 ARM_HOME_AXIS (`0x31`)

| DATA 字节 | 类型 | 定义 |
|---|---|---|
| D0 | uint8 | axis：0=X，1=Y，2=Z |
| D1～D2 | uint16 LE | 快速寻零速度，steps/s，必须为 1～65535 |
| D3～D4 | uint16 LE | 快速寻零加速度，steps/s²；0 使用该轴 MCU 默认加速度 |
| D5～D15 | - | 保留，必须为 0 |

速度只用于传感器未触发时的首次寻零；加速度为 0 时，X/Y/Z 分别使用当前固件的
默认 Home 加速度。若开始前软件坐标可信且非零，MCU 会在同一条 DMA 脉冲轮廓内
按该加速度从请求速度平滑降至末段低速：X/Y 的低速区为 1500 STEP、1500 steps/s，
Z 为 1000 STEP、1000 steps/s；理论坐标到 0 仍未命中传感器时，以同一低速最多
额外搜索 5000 STEP。若软件坐标为 0 而传感器未触发，也只允许低速搜索。上述参数
不改变 `0x31` 帧。ACK 只表示 MCU 已受理请求；必须等待最终状态确认传感器命中并完成置零。

### 7.3 ARM_MOVE_AXIS_ABS (`0x32`)

| DATA 字节 | 类型 | 定义 |
|---|---|---|
| D0 | uint8 | axis：0=X，1=Y，2=Z |
| D1～D4 | int32 LE | 绝对目标逻辑坐标 |
| D5～D8 | uint32 LE | 速度，steps/s；0 使用该轴默认速度 |
| D9～D15 | - | 保留，必须为 0 |

要求对应轴 `position_valid=1`。

### 7.4 ARM_MOVE_AXIS_REL (`0x33`)

| DATA 字节 | 类型 | 定义 |
|---|---|---|
| D0 | uint8 | axis：0=X，1=Y，2=Z |
| D1～D4 | int32 LE | 相对增量；正数为正方向，负数为负方向 |
| D5～D8 | uint32 LE | 速度，steps/s；0 使用该轴默认速度 |
| D9～D15 | - | 保留，必须为 0 |

当前实现以 current 逻辑坐标计算相对目标，MCU 入口本身没有显式拒绝 `position_valid=0`。因此 Android 合同强制要求：只有对应轴 `position_valid=1` 时才允许发送相对运动；不得利用该实现边界绕过 Home。该命令不会伪造 Homed 状态。

### 7.5 ARM_MOVE_TO (`0x34`)

| DATA 字节 | 类型 | 定义 |
|---|---|---|
| D0～D2 | int24 LE | X 绝对目标坐标 |
| D3～D5 | int24 LE | Y 绝对目标坐标 |
| D6～D8 | int24 LE | Z 绝对目标坐标 |
| D9～D10 | uint16 LE | X 最大速度，steps/s，必须非 0 |
| D11～D12 | uint16 LE | Y 最大速度，steps/s，必须非 0 |
| D13～D14 | uint16 LE | Z 最大速度，steps/s，必须非 0 |
| D15 | uint8 | motionMode：`0=SEQUENTIAL`，`1=XYZ_SYNC` |

`motionMode=0`（以及旧 Android 未写入 D15 时的默认值）严格保持 X → Y → Z 串行执行。`motionMode=1` 会让有位移的关节轴同时启动，但 X、Y、Z 分别严格使用 D9～D10、D11～D12、D13～D14 的请求速度，不再按距离降低任何一轴速度，也不承诺同时到达；命令仍须等待所有实际运动轴完成。目标为 0 的轴在理论坐标到零后，或软件坐标本来就是 0/未知但 S1/S2/S3 未触发时，继续向本轴负方向搜索；只有对应 Home 传感器实际触发才确认零点。该模式不是笛卡尔直线插补、DDA 或逆运动学，X/Y 为旋转关节时末端轨迹仍可能有弧度。

### 7.6 ARM_PHASE_BATCH (`0x39`)

`0x39` 使用变长 Phase 批量帧：

```text
AA FE 39 SEQ_L SEQ_H LEN_L LEN_H PAYLOAD[LEN] 55 CRC_L CRC_H
```

Payload 前四字节为 `runId(uint16 LE)`、`phaseCount(uint8)` 和保留字节（必须为 0）；
每条 Phase 固定 19 字节。X、Y、Z 三个 `int24 LE` 字段均为**绝对目标逻辑坐标**，不是相对步数。
每条在上一条实际完成后的当前坐标基础上执行；某轴目标与上一条终点不同，该轴就运动，相同则静止。首条以接收 Batch 时的当前坐标比较，不需要 flags。

| Phase 偏移 | 类型 | 定义 |
|---:|---|---|
| 0～2 | int24 LE | X 绝对目标逻辑坐标 |
| 3～5 | int24 LE | Y 绝对目标逻辑坐标 |
| 6～8 | int24 LE | Z 绝对目标逻辑坐标 |
| 9～10 | uint16 LE | X 终止速度 `xTerminalSpeed`，steps/s；X 本条运动时必须非 0 |
| 11～12 | uint16 LE | X 加速时间 `xAccelerationTime10Ms`，单位 10ms；`0` 表示按 X 终止速度匀速运行 |
| 13～14 | uint16 LE | Y 终止速度 `yTerminalSpeed`，steps/s；Y 本条运动时必须非 0 |
| 15～16 | uint16 LE | Y 加速时间 `yAccelerationTime10Ms`，单位 10ms；`0` 表示按 Y 终止速度匀速运行 |
| 17～18 | uint16 LE | Z 独立速度，steps/s；本条 Z 目标变化时必须非 0 |

X、Y、Z 可以任意组合运动，但一条 Phase 不允许三轴目标全部不变，因为无 DMA 完成事件可用于推进下一条。Z 静止时 `zSpeed` 可为 0；X/Y 的频率范围均为 `0..50000 steps/s`。

同一 Batch 内 X/Y 可在 Phase 边界反向，但反向前一条的终止速度必须不高于 500 steps/s；否则 MCU 在输出任何 STEP 前以 CONFIG 拒绝。反向时 MCU 先停止该轴 DMA、使 STEP 保持低电平并写入 DIR，再以非阻塞 1ms 建立等待后从 500 steps/s 重新起步；同向轴仍直接续装 DMA。Z 没有 Phase 速度曲线，批次内仍不得反向。每根轴第一次实际参与移动时从 500 steps/s 安全起步；某条仅移动 Z 时，不会清除 X/Y 已继承的速度。

#### 速度规则与完成条件

| 条件 | X/Y 实际行为 |
|---|---|
| 首次参与运动，`accelerationTime10Ms > 0` | 从 500 steps/s 起步；距离足够时按终止速度与加速时间换算恒定加速度。 |
| 后续再次参与运动，`accelerationTime10Ms > 0` | 从本轴上一条终止速度起步；距离足够时按本条加速时间改变速度。 |
| `accelerationTime10Ms = 0` | 不执行加速或减速，首个 STEP 即按本条终止速度匀速运行。 |
| 行程太短 | MCU 自动压缩实际加速时间，按本段步数提高加速度，使理论段尾达到终止速度后再续接下一条。 |
| 终止速度为 0 或大于 50000 | 在输出任何 STEP 前以 `CONFIG` 拒绝。 |

加速时间线上单位为 **10ms**，例如字段值 `50` 表示 500ms；它是正常距离下的速度变化时间，不是动作总时长。MCU 先换算为毫秒后计算 `S_need=(v0+v1)*t/2`：本段脉冲数不少于 `S_need` 时严格使用上位机时间；若实际位移大于 `S_need`，到达终止速度后会以该速度继续匀速输出剩余 STEP；不足时以 `a=|v1²-v0²|/(2*S)` 重算加速度，优先保证段尾速度连续。

因此，若需要在一个指定坐标处刚好降至低速并紧接反向，不能只填写很短的加速时间：必须让 `S_need` 接近或大于本段实际位移。否则减速完成后会出现低速匀速段。例如从 `20000` 降至 `500 steps/s`、位移为 `4000 steps` 时，时间字段应至少填写 `40`（400ms），使短距离规则在段末才到达 `500 steps/s`。动作完成条件始终是本条所有参与轴实际输出完目标 STEP 脉冲，不能把 ACK 或达到终止速度误认为动作完成。

#### 单条报文示例

以下一条 Phase 让 X 从安全起步加速到 3000 steps/s、耗时 500ms（字段值为 50），Y 以 2800 steps/s 匀速运行，Z 静止：

| 偏移 | 值 | 含义 |
|---:|---:|---|
| 9～10 | `3000` | X 终止速度，steps/s |
| 11～12 | `50` | X 加速时间，10ms（即 500ms） |
| 13～14 | `2800` | Y 终止速度，steps/s |
| 15～16 | `0` | Y 匀速模式 |
| 17～18 | `0` | Z 不运动时的占位速度 |

该条还必须让 X 或 Y 的绝对目标坐标与当前坐标不同；三轴坐标都不变时会被拒绝，因为没有 DMA 完成事件推进下一条。

本版与所有历史 `0x39` 格式均不兼容：最初版本每条 16B，使用共享 `f0/f1`；随后版本每条 20B，末尾带 flags；上一版每条 19B 使用 X/Y 起始频率和结束频率；本版每条仍为 19B，但 X/Y 改为各自的终止速度和加速时间，由坐标变化决定运动轴。上位机必须按新版字段语义重建请求并重新计算 CRC。

所有参与轴完成最后一个 DMA chunk 后，MCU 在同一 DMA TC 中断上下文提交当前坐标并直接启动下一条 Phase，不经过主循环、没有固定延时。连续同方向且下一条仍需运动的 X/Y 轴不会关闭 TIM5/TIM6：仅重装下一条 DMA 计数与速度参数；下一条静止的轴、最终条、STOP、限位或故障才完整关闭 DMA/Timer。实际电机是否仍有可感知机械冲击，取决于相邻条边界频率是否连续及现场负载。

最大 16 条时，完整 `0x39` 帧为 318B；在 115200 baud、8N1 下纯串口发送时间约 27.6ms。10 条约 204B，约 17.7ms；这都是启动前一次性下发时间，不在已启动 Batch 的 Phase 边界重新发送。

#### 上位机发送前检查

1. 每条至少让 X、Y、Z 中一轴的绝对目标坐标发生变化。
2. X/Y 实际运动时，终止速度填写 `1..50000 steps/s`；加速时间字段可填写 `0..65535`，单位为 10ms（最大 655350ms）。
3. Z 实际运动时，`zSpeed` 必须非 0；Z 静止时可填写 0。
4. 同一 Batch 内每轴只能朝一个方向运动；需要反向时拆成新的 Batch，并等待前一 Batch 终态成功。
5. ACK 仅表示 MCU 已接收完整 Batch；必须继续通过 page3 查询原始 `CMD=0x39` 与原始 SEQ 的 `COMPLETED + OK` 终态。

#### 固件回归用例

| 类别 | 输入重点 | 预期结果 |
|---|---|---|
| 正常加速 | X/Y 位移不少于 `S_need`、终止速度有效、加速时间字段为 100（1000ms） | 首段从 500 steps/s 起步，严格按 1000ms 计算加速度。 |
| 极短加速 | X/Y 位移小于 `S_need`、终止速度有效、加速时间字段为 100（1000ms） | 自动提高加速度，理论段尾达到终止速度并可连续续接下一条。 |
| 同向续段 | 连续两条 X/Y 都同方向且均有位移 | 中间边界不调用轴 STOP，保留 TIM 时基并直接续装下一条 DMA。 |
| 简单匀速 | X/Y 加速时间字段为 0（0ms） | ACK 受理，驱动收到 0ms，首个 STEP 使用终止速度。 |
| 极端零速度 | 实际运动的 X 或 Y 终止速度为 0 | `CONFIG` 拒绝，不能输出任何 STEP。 |
| 极端超范围 | X 或 Y 终止速度为 50001 steps/s | `CONFIG` 拒绝，不能输出任何 STEP。 |
| 极端无位移 | X、Y、Z 目标均与当前坐标相同 | `CONFIG` 拒绝，避免没有 DMA 完成事件时 Batch 卡住。 |
| 安全方向 | 同一轴跨条改变方向 | 在启动首条前 `CONFIG` 拒绝，防止运行中重写 DIR。 |

### 7.7 ARM_MOVE_TO_DELAYED (`0x40`)

`0x40` 是独立于固定 24B V2 和 `0x39` Phase 的单字节 LEN 请求：

```text
AA FE 40 SEQ_L SEQ_H LEN PAYLOAD[LEN] 55 CRC_L CRC_H
```

CRC 覆盖从 `AA` 到 `55`（含）之前的所有字节。`LEN` 为单字节，范围 `19..255`；
完整帧长度为 `LEN + 9`。ACK 仅表示计划已被 MCU 接受，延迟中的轴尚未启动，必须继续
通过 page3 等待原始 `CMD=0x40`、原始 SEQ 的终态。

| Payload 偏移 | 类型 | 定义 |
|---:|---|---|
| 0～2 | int24 LE | X 绝对目标逻辑坐标 |
| 3～5 | int24 LE | Y 绝对目标逻辑坐标 |
| 6～8 | int24 LE | Z 绝对目标逻辑坐标 |
| 9～10 | uint16 LE | X 速度，steps/s，必须非 0 |
| 11～12 | uint16 LE | Y 速度，steps/s，必须非 0 |
| 13～14 | uint16 LE | Z 速度，steps/s，必须非 0 |
| 15 | uint8 | 基础 flags；当前必须为 0 |
| 16 | uint8 | X 启动延时，单位为 100ms |
| 17 | uint8 | Y 启动延时，单位为 100ms |
| 18 | uint8 | Z 启动延时，单位为 100ms |
| 19～LEN-1 | TLV | 可选扩展区 |

三个延时均相对 MCU 接受请求时刻计算。到期轴立即以自己的速度启动，不等待其他轴完成，
且不进行 X/Y 同步配速或同时到位承诺。任一轴启动或运行失败时，MCU 停止已经运行的轴并
取消尚未到期的轴；STOP 同样取消全部未启动计划。坐标有效性与普通绝对移动一致，坐标未知
时请求被拒绝。目标为 0 的轴先按可信坐标移动到理论零点；对应 S1/S2/S3 未触发时，再朝
Home 方向每段最多搜索 5000 个 STEP，最多三段。传感器命中会立即停止 STEP/DMA 并提交物理
零点；三段均未命中则以 Home 超时结束整个 `0x40` 请求。

扩展区采用 `TAG(1) + LENGTH(1) + VALUE[LENGTH]`。`TAG=0`、TLV 越界和未知关键 TAG
（高位为 1）会拒绝请求；未知非关键 TAG（高位为 0）会被跳过，使后续字段可以追加而不改变
基础 19 字节的解释。

### 7.8 ARM_MOVE_TO_SAFE (`0x35`)

| DATA 字节 | 类型 | 定义 |
|---|---|---|
| D0～D2 | int24 LE | X 绝对目标坐标 |
| D3～D5 | int24 LE | Y 绝对目标坐标 |
| D6～D8 | int24 LE | Z 绝对目标坐标 |
| D9～D10 | uint16 LE | X 最大速度，steps/s，必须非 0 |
| D11～D12 | uint16 LE | Y 最大速度，steps/s，必须非 0 |
| D13～D14 | uint16 LE | Z 最大速度，steps/s，必须非 0 |
| D15 | uint8 | 仅接受 `0=SEQUENTIAL` |

要求三轴坐标有效且 SafeMove 配置已启用。当前 Z 数值越大位置越低：当 X/Y 需要变化且 `currentZ > SAFE_Z` 时，顺序为 Raise Z → X → Y → Final Z；否则跳过 Raise Z。各阶段串行，不做插补。`D15=1` 被拒绝，因为同步启动会绕过已验证的 SafeMove 防撞路径。

### 7.9 ARM_STOP (`0x36`)

| DATA 字节 | 定义 |
|---|---|
| D0～D15 | 保留，必须为 0 |

STOP 总是针对 MCU 当前 RobotArm 管理任务，不携带要停止任务的 SEQ。

即使没有活动任务，STOP 仍返回 ACCEPTED ACK，并把状态快照中的 `last_move_end_reason/error_code` 更新为 STOPPED，但不会生成没有原任务可关联的 EVENT。

### 7.10 ARM_CLEAR_ERROR (`0x37`)

| DATA 字节 | 定义 |
|---|---|
| D0～D15 | 保留，必须为 0 |

只清除管理层 ERROR 和状态机错误状态，不恢复 `position_valid`，也不伪造 `homed`。忙碌时返回 BUSY。

### 7.11 ARM_STATUS (`0x38`)

| DATA 字节 | 定义 |
|---|---|
| D0 | page：0～5 |
| D1～D15 | 保留，必须为 0 |

合法查询直接返回一帧 `ARM_STATUS_RSP(0x72)`，不发送 ACK。

## 8. ACK 格式 (`0x70`)

ACK 帧的 SEQ 与被确认请求一致。

| DATA 字节 | 定义 |
|---|---|
| D0 | 原请求 CMD |
| D1 | ACK 状态：0=ACCEPTED，1=REJECTED |
| D2 | result：RobotArmResult 或协议错误码 |
| D3～D15 | 保留，固定为 0 |

语义：

- `D1=ACCEPTED, D2=ROBOT_ARM_OK`：请求已被 MCU 接受。对异步命令，这不代表动作完成，Android 必须继续轮询 page3。
- `D1=REJECTED`：请求未启动，不会为该请求产生终态。
- 零位移命令也会先返回 ACCEPTED ACK，随后将 COMPLETED 终态保存到 page3。

## 9. EVENT 格式 (`0x71`)

`0x71` 的 DATA 语义用于 page3 中的终态字段。同一已接受任务只保存一个最终终态，MCU 不主动发送 EVENT。

| DATA 字节 | 定义 |
|---|---|
| D0 | 原异步请求 CMD |
| D1 | Event Type |
| D2 | RobotArmResult，表示最终结果或失败原因 |
| D3 | axis：单轴任务为 0/1/2；组合任务为 `0xFF` |
| D4～D15 | 保留，固定为 0 |

### 9.1 Event Type 完整数值表

| 值 | 名称 | 含义 |
|---:|---|---|
| 0 | COMPLETED | 非 Home 任务正常完成 |
| 1 | STOPPED | 被 STOP 终止 |
| 2 | LIMIT | 非 Home 任务因 Soft Limit，或已在 Home 零点又继续请求负方向而终止；首次命中 S1/S2/S3 且目标为 0 不产生该终态 |
| 3 | TIMEOUT | 非 Home 任务运动超时 |
| 4 | INTERLOCK | 非 Home 任务因安全互锁终止 |
| 5 | SENSOR_ERROR | 非 Home 任务因传感器条件错误终止 |
| 6 | DRIVER_ERROR | 非 Home 任务因底层完成条件或驱动错误终止 |
| 7 | HOME_COMPLETED | HomeAxis 或 HomeAll 正常完成 |
| 8 | HOME_FAILED | HomeAxis 或 HomeAll 失败；具体原因读取 D2 |

Home 命令失败时统一使用 `HOME_FAILED`，例如 Home 超时为 `D1=HOME_FAILED, D2=ROBOT_ARM_ERR_HOME_TIMEOUT`，而不是 `D1=TIMEOUT`。

## 10. STATUS_RSP (`0x72`)

STATUS_RSP 的 SEQ 与 STATUS 请求一致。

### 10.1 page 0：状态与标志

| DATA 字节 | 定义 |
|---|---|
| D0 | page，固定 0 |
| D1 | arm_state |
| D2 | operation |
| D3 | error_code 低 8 位；当前公开结果码均可完整表示 |
| D4 | X axis_state |
| D5 | Y axis_state |
| D6 | Z axis_state |
| D7 | homed_flags |
| D8 | position_valid_flags |
| D9 | sensor_flags |
| D10 | last_move_end_reason |
| D11 | home_state |
| D12 | move_to_state |
| D13 | safe_move_state |
| D14～D15 | 保留，固定为 0 |

#### homed_flags（D7）

| bit | 掩码 | 定义 |
|---:|---:|---|
| 0 | `0x01` | X homed |
| 1 | `0x02` | Y homed |
| 2 | `0x04` | Z homed |
| 3～7 | - | 保留 |

#### position_valid_flags（D8）

| bit | 掩码 | 定义 |
|---:|---:|---|
| 0 | `0x01` | X current 坐标可信 |
| 1 | `0x02` | Y current 坐标可信 |
| 2 | `0x04` | Z current 坐标可信 |
| 3～7 | - | 保留 |

#### sensor_flags（D9）

上报值已经统一为 `released=0, triggered=1` 的逻辑语义；Android 不应再次取反。

| bit | 掩码 | 定义 |
|---:|---:|---|
| 0 | `0x01` | S1 = X_HOME |
| 1 | `0x02` | S2 = Y_HOME |
| 2 | `0x04` | S3 = Z_HOME / Z upper limit |
| 3～7 | - | 保留 |

### 10.2 page 1：当前坐标

| DATA 字节 | 类型 | 定义 |
|---|---|---|
| D0～D3 | int32 LE | current X |
| D4～D7 | int32 LE | current Y |
| D8～D11 | int32 LE | current Z |
| D12 | uint8 | page 标识，固定 1 |
| D13～D15 | - | 保留，固定为 0 |

只有 page 0 对应轴的 `position_valid` 为 1 时，Android 才能把 current 坐标用于绝对运动和位置显示判断。数值存在不代表数值可信。

### 10.3 page 2：目标坐标

| DATA 字节 | 类型 | 定义 |
|---|---|---|
| D0～D3 | int32 LE | target X |
| D4～D7 | int32 LE | target Y |
| D8～D11 | int32 LE | target Z |
| D12 | uint8 | page 标识，固定 2 |
| D13～D15 | - | 保留，固定为 0 |

对 MoveToSafe，page 2 返回最终 XYZ 目标，而不是当前正在执行的中间 Safe Z 目标。

### 10.4 page 3：最近一次异步终态

page3 的 `STATUS_RSP` SEQ 属于本次 `ARM_STATUS` 查询；Android 必须使用 D2～D4 的原请求 CMD/SEQ 匹配已 ACK 的异步动作。读取不会清除终态，MCU 也不会主动发送 `0x71`。

| DATA 字节 | 定义 |
|---|---|
| D0 | page 标识，固定 3 |
| D1 | terminal_valid：0=尚无终态，1=存在终态 |
| D2 | 原异步请求 CMD，例如单轴 Home 为 `0x31` |
| D3～D4 | 原异步请求 SEQ，uint16 LE |
| D5 | 固定 `0x71`，表示 D6～D7 使用 EVENT 终态语义 |
| D6 | Event Type |
| D7 | RobotArmResult，表示最终结果或失败原因 |
| D8～D15 | 保留，固定为 0 |

### 10.5 page 5：原请求受理与终态可查状态

Page 5 用于 ACK 丢失或回包无法匹配时，按原异步请求的 CMD+SEQ 核对 MCU 是否已受理。`STATUS_RSP` 帧头的 SEQ 仍属于本次 STATUS 查询，不是原动作 SEQ。查询不清除记录，也不改变机械臂动作。

| DATA 字节 | 定义 |
|---|---|
| D0 | page 标识，固定 5 |
| D1 | 请求状态：0=无记录，1=已受理且终态未生成，2=终态已生成 |
| D2 | D1 非 0 时为原异步请求 CMD，否则为 0 |
| D3～D4 | D1 非 0 时为原异步请求 SEQ，uint16 Little Endian，否则为 0 |
| D5～D15 | 保留，固定为 0 |

- `D1=1` 只保证对应 CMD+SEQ 已受理、终态尚未生成；执行层可能处于启动或收尾间隙，不保证查询瞬间仍有 STEP 脉冲。
- `D1=2` 只表示对应终态可查，不代表成功；Android 必须到 page3 核对同一 CMD+SEQ，并读取终态类型与结果码。
- 有新活动任务时优先报告新任务；否则报告最近一次终态。旧终态在新任务执行期间仍保留于 page3，直到产生新的终态。若 D2～D4 与待确认请求不一致，不能据此判定该请求未被 MCU 接收。
- MCU 只保存最近一次终态；Android 应在发送下一条异步任务前读取并处理当前任务的 page3 终态，避免被后续终态覆盖。`D1=0` 或未匹配原 CMD+SEQ 都不能证明原请求未被接收，不得据此直接重发运动命令。

## 11. 状态枚举

### 11.1 arm_state

| 值 | 名称 |
|---:|---|
| 0 | IDLE |
| 1 | MOVING |
| 2 | HOMING |
| 3 | ERROR |

### 11.2 operation

| 值 | 名称 |
|---:|---|
| 0 | NONE |
| 1 | MOVE_X |
| 2 | MOVE_Y |
| 3 | MOVE_Z |
| 4 | MOVE_TO |
| 5 | MOVE_TO_SAFE |
| 6 | HOME_X |
| 7 | HOME_Y |
| 8 | HOME_Z |
| 9 | HOME_ALL |

### 11.3 axis_state

| 值 | 名称 |
|---:|---|
| 0 | IDLE |
| 1 | MOVING |
| 2 | HOMING |
| 3 | ERROR |

### 11.4 home_state

| 值 | 名称 |
|---:|---|
| 0 | IDLE |
| 1 | CHECK_SENSOR |
| 2 | BACKOFF_IF_ACTIVE |
| 3 | SEEK_FAST |
| 4 | BACKOFF_AFTER_TRIGGER |
| 5 | SEEK_SLOW |
| 6 | DONE |
| 7 | ERROR |

### 11.5 move_to_state

| 值 | 名称 |
|---:|---|
| 0 | IDLE |
| 1 | X_START |
| 2 | X_WAIT |
| 3 | Y_START |
| 4 | Y_WAIT |
| 5 | Z_START |
| 6 | Z_WAIT |
| 7 | DONE |
| 8 | ERROR |

### 11.6 safe_move_state

| 值 | 名称 |
|---:|---|
| 0 | IDLE |
| 1 | PREPARE |
| 2 | RAISE_Z_START |
| 3 | RAISE_Z_WAIT |
| 4 | X_START |
| 5 | X_WAIT |
| 6 | Y_START |
| 7 | Y_WAIT |
| 8 | FINAL_Z_START |
| 9 | FINAL_Z_WAIT |
| 10 | DONE |
| 11 | ERROR |

### 11.7 last_move_end_reason

| 值 | 名称 |
|---:|---|
| 0 | NONE |
| 1 | COMPLETED |
| 2 | STOPPED |
| 3 | SENSOR |
| 4 | LIMIT |
| 5 | INTERLOCK |
| 6 | TIMEOUT |
| 7 | DRIVER_ERROR |

## 12. RobotArmResult 完整数值表

| 值 | 名称 | Android 处理建议 |
|---:|---|---|
| 0 | OK | 请求被接受或任务成功 |
| 1 | BUSY | MCU 有未结束任务或清错时仍在运动；等待当前 EVENT/状态结束后再由用户决定是否重试 |
| 2 | POSITION_UNKNOWN | 至少一个所需坐标不可信；禁止运动并引导用户完成 Home，不得在 Android 侧伪造有效坐标 |
| 3 | NOT_HOMED | 需要 Home 条件但尚未建立原点；当前协议保留该结果值 |
| 4 | LIMIT | 目标越过启用的 Soft Limit，或轴已在对应 S1～S3 Home 零点且又请求继续负方向；拒绝时不产生 STEP。负向运行首次命中 Home 且目标为 0 时是正常归零，不返回 LIMIT |
| 5 | INTERLOCK | SafeMove 转换不满足安全高度或安全策略；不得绕过后继续下一轴 |
| 6 | DRIVER | 底层驱动拒绝启动，或 Busy 结束但完成步数证据不完整 |
| 7 | SENSOR | 传感器快照未就绪，或 Home 退让后传感器未可靠释放 |
| 8 | HOME_TIMEOUT | Home 总时间或寻边步数耗尽；Home 失败，相关轴 homed/position_valid 清零 |
| 9 | MOVE_TIMEOUT | 普通运动超过计算超时；活动轴 position_valid 清零 |
| 10 | STOPPED | 任务被 STOP 终止；正在运动的轴 position_valid 清零 |
| 11 | NOT_SUPPORTED | 功能或轴不受支持；当前公开 V2 请求通常会在协议层先返回更明确错误 |
| 12 | CONFIG | Home/Soft Limit/SafeMove 所需生产参数未启用或无效；不得由 Android 猜测参数绕过 |

协议层错误码也放在 ACK 的 D2，但不属于 RobotArmResult：

| 值 | 名称 |
|---:|---|
| `0x80` | BAD_AXIS |
| `0x81` | BAD_CMD |
| `0x82` | BAD_PAGE |

### 12.1 Android 对关键结果的处理边界

- BUSY：本次新请求没有启动。等待当前异步任务在 Page 3 出现匹配终态，或通过 STATUS 确认空闲后再让用户决定是否重试。
- POSITION_UNKNOWN：坐标不可作为运动依据。停止发送绝对、相对和组合运动，引导现场完成 Home；禁止在 Android 内把 valid 强制改为 1。
- CONFIG：所需 MCU 生产参数仍禁用或无效。不得通过换用旧直驱命令绕过；应由固件/机械标定流程解决。
- LIMIT：若出现在 REJECTED ACK 中，本次请求没有产生 STEP；若出现在 Page 3 终态结果中，表示运行中遇到限位，活动轴坐标已经不可信。
- TIMEOUT：Page 3 的 Event Type 为 TIMEOUT 时，其结果码进一步区分 HOME_TIMEOUT 或 MOVE_TIMEOUT。相关轴需要处理坐标失效，不能直接续跑。
- INTERLOCK：安全转换条件不成立。Android 必须终止当前动作链，不得自行跳过 Raise Z 或启动后续轴。

Android 必须联合判断 ACK 状态、Page 3 的 Event Type 和 result，不能只凭其中一个字段推断完整结果。

## 13. 完整交互时序

### 13.1 异步命令

适用于 `0x30..0x35`：

```text
Android                         MCU
   | ---- Request, SEQ=N ------> |
   | <--- ACK ACCEPTED, SEQ=N -- |
   |       动作异步执行           |
   | ---- STATUS Page 5, SEQ=Q ->|
   | <- STATUS_RSP, SEQ=Q ------- |  DATA 中为原 CMD/SEQ 和受理状态
   | ---- STATUS Page 3, SEQ=R ->|
   | <- STATUS_RSP, SEQ=R ------- |  DATA 中为原 CMD/SEQ 和最终结果
```

- ACK ACCEPTED 只表示启动请求已接受。
- ACK 丢失或错位时可查询 Page 5，但只有 DATA 中的原 CMD/SEQ 匹配才能关联该任务。
- 最终完成、停止或失败以 Page 3 中匹配原 CMD/SEQ 的终态为准；MCU 不主动发送 `0x71`。
- ACK REJECTED 后不会为该请求生成终态；同一已受理任务只生成一次终态。

### 13.2 STATUS 查询

```text
Android                         MCU
   | ---- STATUS, SEQ=N -------> |
   | <- STATUS_RSP, SEQ=N ------ |
```

STATUS 不发送 ACK。Android 按需查询 page 0～5，并使用每次 STATUS 请求自己的 SEQ 匹配回复；Page 3 和 Page 5 的 DATA 中另行携带原异步请求的 CMD/SEQ。

### 13.3 STOP 与原任务 SEQ

例如 MoveTo 的 SEQ=105，STOP 的 SEQ=106：

```text
Android                              MCU
   | ---- MOVE_TO, SEQ=105 ---------> |
   | <--- ACK ACCEPTED, SEQ=105 ----- |
   | ---- STOP, SEQ=106 ------------> |
   | <--- ACK ACCEPTED, SEQ=106 ----- |  STOP 请求自己的确认
   | ---- STATUS Page 3, SEQ=107 ---> |
   | <--- STATUS_RSP, SEQ=107 -------- |  DATA 中为原 MOVE_TO SEQ=105 的 STOPPED 终态
```

- STOP ACK 必须匹配 STOP 请求的 SEQ。
- Page 3 的 STOPPED 终态必须匹配被中止任务的原始 CMD/SEQ。
- MCU 不会用 STOP 的 SEQ 伪装原任务终态。
- 如果没有活动任务，STOP 仍返回 ACCEPTED ACK，但不会凭空生成 STOPPED 终态。
- 如果原任务终态已经产生，STOP 不会再制造第二个冲突终态。

## 14. 非法帧与非法请求行为

| 情况 | MCU 行为 |
|---|---|
| CRC 错误 | 丢弃整帧，不发送 ACK/STATUS |
| 帧头、V2 标记、固定尾标记或长度不合法 | 不进入命令层，不发送响应；解析器尝试从后续 `0xAA` 重新同步 |
| 非法 CMD | 无活动任务时返回 REJECTED ACK，result=`0x81 BAD_CMD` |
| 非法 axis | 无活动任务时返回 REJECTED ACK，result=`0x80 BAD_AXIS`，不产生 STEP |
| 非法 STATUS page | 返回 REJECTED ACK，result=`0x82 BAD_PAGE` |
| 活动异步任务尚未完整结束时收到新的动作或未知 CMD | 返回 REJECTED ACK，result=`ROBOT_ARM_ERR_BUSY`，保护原任务 CMD/SEQ 与终态关联 |

因为 CRC 错误帧中的 CMD/SEQ 不可信，Android 不应期待 MCU 对 CRC 错误进行否定应答。Android 自身也必须先验证 MCU 响应 CRC，再更新任务状态。

## 15. V1/V2 共存

- V1 与 V2 共用 USART1 RS485、115200 baud 和同一字节流入口。
- 收到 `0xAA` 后，第二字节为 `0xFE` 时按 V2 固定 24B 解析；否则按既有 V1 固定 10B 解析。
- V1 格式保持为 `AA CMD D0..D5 55 SUM`，校验为偏移 0～7 的 8 位累加和。
- V1 帧继续进入既有 V1 命令处理；V2 RobotArm 帧进入独立 V2 命令层。
- V1 与 V2 各有独立的 4 帧接收队列；队列已满时丢弃最新到达的完整帧，因此该帧不会产生响应。Android 应等待响应、控制发送节奏，不能无间隔无限突发。
- Android 不得在一帧尚未发送完整时穿插另一协议的字节。
- V1 的 CMD=`0xFE` 会与 V2 标记冲突，不应使用。
- 旧 V1 步进直驱命令会绕过 RobotArm 坐标管理；执行后 MCU 会使对应轴 `position_valid` 失效。Android 新功能不得把这些旧命令与 V2 绝对运动混用。
