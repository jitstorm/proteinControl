/* RobotArm 串口日志离线解析器；字段语义与 User/protocol_v2.c、User/robot_arm_protocol.c 对齐。 */
(function (root) {
  "use strict";

  const commands = { 0x30: "三轴 Home", 0x31: "单轴 Home", 0x32: "单轴绝对移动", 0x33: "单轴相对移动", 0x34: "XYZ 移动", 0x35: "Safe Z 移动", 0x36: "停止任务", 0x37: "清除错误", 0x38: "查询状态", 0x39: "Phase 批量移动", 0x40: "XYZ 错峰移动", 0x70: "ACK", 0x71: "EVENT", 0x72: "状态响应" };
  const v1Commands = { 0x01: "HC165 输入", 0x05: "单向电机立即动作", 0x06: "单向电机定时动作", 0x08: "单向电机运行状态", 0x21: "热电偶温度" };
  const results = ["OK", "BUSY", "POSITION_UNKNOWN", "NOT_HOMED", "LIMIT", "INTERLOCK", "DRIVER", "SENSOR", "HOME_TIMEOUT", "MOVE_TIMEOUT", "STOPPED", "NOT_SUPPORTED", "CONFIG"];
  const protocolErrors = { 0x80: "BAD_AXIS", 0x81: "BAD_CMD", 0x82: "BAD_PAGE" };
  const events = ["COMPLETED", "STOPPED", "LIMIT", "TIMEOUT", "INTERLOCK", "SENSOR_ERROR", "DRIVER_ERROR", "HOME_COMPLETED", "HOME_FAILED"];
  const armStates = ["IDLE", "MOVING", "HOMING", "ERROR"];
  const operations = ["NONE", "MOVE_X", "MOVE_Y", "MOVE_Z", "MOVE_TO", "MOVE_TO_SAFE", "HOME_X", "HOME_Y", "HOME_Z", "HOME_ALL"];
  const axisStates = ["IDLE", "MOVING", "HOMING", "ERROR"];
  const endReasons = ["NONE", "COMPLETED", "STOPPED", "SENSOR", "LIMIT", "INTERLOCK", "TIMEOUT", "DRIVER_ERROR"];
  const homeStates = ["IDLE", "CHECK_SENSOR", "BACKOFF_IF_ACTIVE", "SEEK_FAST", "BACKOFF_AFTER_TRIGGER", "SEEK_SLOW", "SEEK_KNOWN", "EXTRA_SEARCH", "UNKNOWN_SEARCH", "DONE", "ERROR"];
  const moveStates = ["IDLE", "X_START", "X_WAIT", "Y_START", "Y_WAIT", "Z_START", "Z_WAIT", "DONE", "ERROR", "XYZ_START", "XYZ_WAIT", "DELAYED_WAIT"];
  const safeStates = ["IDLE", "PREPARE", "RAISE_Z_START", "RAISE_Z_WAIT", "X_START", "X_WAIT", "Y_START", "Y_WAIT", "FINAL_Z_START", "FINAL_Z_WAIT", "DONE", "ERROR"];
  const motorResults = ["OK", "INVALID_MOTOR", "INVALID_ACTION", "INVALID_SENSOR", "INVALID_TIME", "UNSUPPORTED"];

  /** 把枚举值转为名称；未知版本的值保持十六进制，避免猜测含义。 */
  function named(table, value) { return table[value] === undefined ? `未知(${hex(value)})` : table[value]; }
  /** 将一字节命令或错误码格式化，供请求关联和故障显示。 */
  function hex(value) { return `0x${value.toString(16).toUpperCase().padStart(2, "0")}`; }
  /** 按固件的低字节在前规则读取 16 位无符号数。 */
  function u16(data, index) { return data[index] | (data[index + 1] << 8); }
  /** 读取 24 位补码逻辑坐标，单位为 STEP。 */
  function i24(data, index) { const n = data[index] | (data[index + 1] << 8) | (data[index + 2] << 16); return n & 0x800000 ? n - 0x1000000 : n; }
  /** 读取 32 位补码逻辑坐标，单位为 STEP。 */
  function i32(data, index) { return (data[index] | (data[index + 1] << 8) | (data[index + 2] << 16) | (data[index + 3] << 24)); }
  /** 读取 32 位无符号速度，单位为 steps/s。 */
  function u32(data, index) { return i32(data, index) >>> 0; }
  /** 按 CRC16-CCITT-FALSE 校验线上从 AA 到 55 的字节。 */
  function crc16(data) {
    let crc = 0xFFFF;
    for (const byte of data) {
      crc ^= byte << 8;
      for (let bit = 0; bit < 8; bit++) crc = ((crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1)) & 0xFFFF;
    }
    return crc;
  }
  /** 根据硬件轴编号返回名称；组合任务用 FF 表示无单一轴。 */
  function axis(value) { return value === 0xFF ? "XYZ" : named(["X", "Y", "Z"], value); }
  /** 将 RobotArmResult 和协议层拒绝码分开解释。 */
  function result(value) { return results[value] || protocolErrors[value] || `未知(${hex(value)})`; }
  /** 从位掩码列出已 Home、坐标有效或已触发传感器对应的轴。 */
  function flags(value, labels) { return labels.filter((_, i) => value & (1 << i)).join("、") || "无"; }

  /**
   * 给筛选器提供源码已确认的命令名称；未知命令只显示编号。
   * @param {number} value 线上 CMD 的一字节数值。
   * @return {string} V1 或 V2 命令名称；未知值返回“未知命令”。
   */
  function commandName(value) { return commands[value] || v1Commands[value] || "未知命令"; }

  /**
   * 解析一行抓包日志中的 HEX 帧，不执行任何串口发送。
   * @param {string} line 一行可带时间、方向和附加文字的日志。
   * @param {number} lineNumber 输入中的行号，用于定位错误。
   * @param {number|undefined} expectedStatusPage 同 SEQ 的状态查询页；缺失时按响应字段识别。
   * @return {object|null} 可识别帧的解码结果；没有 HEX 帧时返回 null。
   */
  function parseLine(line, lineNumber, expectedStatusPage) {
    // 1. 从 Android 日志行提取原始串口帧，保留时间和收发方向供现场对照。
    const match = line.match(/\b(AA(?:FE)?[0-9A-Fa-f]{16,})\b/i);
    if (!match) return null;
    const raw = match[1].toUpperCase();
    const bytes = raw.match(/../g).map(part => parseInt(part, 16));
    const prefix = line.slice(0, match.index);
    const time = (prefix.match(/\[(\d\d:\d\d:\d\d)\]/) || [])[1] || "—";
    const direction = prefix.includes(" >> ") ? "请求 →" : prefix.includes(" << ") ? "← 回复" : "方向未知";
    const row = { line: lineNumber, time, direction, raw, protocol: bytes[1] === 0xFE ? "V2" : "V1", valid: false, severity: "bad", summary: "", details: "", cmd: bytes[2], seq: null, kind: "invalid" };
    // 2. V1 使用固定 10B 和加和校验；业务解释只覆盖已从固件确认的命令。
    if (bytes[1] !== 0xFE) {
      if (bytes.length !== 10) row.summary = `V1 帧长错误：${bytes.length} 字节，应为 10 字节`;
      else if (bytes[8] !== 0x55) row.summary = "V1 尾字节错误";
      else {
        const sum = bytes.slice(0, 8).reduce((a, b) => (a + b) & 0xFF, 0);
        if (sum !== bytes[9]) row.summary = `V1 SUM 错误：收到 ${hex(bytes[9])}，应为 ${hex(sum)}`;
        else {
          row.valid = true; row.severity = "muted"; row.cmd = bytes[1]; row.kind = "v1";
          const d = bytes.slice(2, 8);
          row.summary = `V1 命令 ${hex(row.cmd)}`;
          row.details = `D0～D5: ${d.map(hex).join(" ")}`;
          if (row.cmd === 0x01) { row.summary = direction === "请求 →" ? "V1 查询 HC165 输入" : "V1 HC165 输入快照"; row.details += direction === "请求 →" ? "；请求触发输入快照回复" : "；D0/D1 是输入位图，具体传感器位需按硬件映射核对"; }
          else if (row.cmd === 0x05) { row.summary = "V1 单向电机立即动作"; row.details += `；电机 MT${d[0]}；动作 ${d[1] === 0 ? "停止" : d[1] === 1 ? "启动" : "无效"}；回复回显参数，不能仅凭回显确认实际运转`; }
          else if (row.cmd === 0x06) {
            row.summary = "V1 单向电机定时动作";
            row.details += `；电机 MT${d[0]}；时长 ${u16(d, 1) * 100} ms；${direction === "请求 →" ? "等待参数校验回复，不能视为已运行" : `D3 校验结果 ${named(motorResults, d[3])} (${hex(d[3])})，回复不代表定时动作已结束`}`;
            if (direction === "← 回复") { row.resultCode = d[3]; row.resultLabel = named(motorResults, d[3]); if (d[3] !== 0) row.severity = "bad"; }
          }
          else if (row.cmd === 0x08) { row.summary = direction === "请求 →" ? "V1 查询单向电机状态" : "V1 单向电机运行位图"; row.details += direction === "请求 →" ? "；查询帧不携带参数" : `；D0/D1/D2 位图 ${d.slice(0, 3).map(hex).join("/")}，异常回复可使用错误码`; }
          else if (row.cmd === 0x21) { row.summary = direction === "请求 →" ? "V1 查询热电偶温度" : "V1 热电偶温度"; row.details += direction === "请求 →" ? "；请求温度回复" : `；上报值 ${(d[0] << 8) | d[1]}（固件将热电偶读数转为整数，单位按现场标定核对）`; }
          else row.details += "；该 V1 命令暂不解释业务字段";
        }
      }
      return row;
    }
    if (bytes.length < 8) { row.summary = "V2 帧过短"; return row; }
    const cmd = bytes[2];
    // 3. V2 固定帧和 0x39/0x40 变长请求分别计算尾字节位置及 CRC 覆盖范围。
    let expected = 24;
    let tail = 21;
    let dataStart = 5;
    let payloadLength = 16;
    if (cmd === 0x39) { if (bytes.length < 7) { row.summary = "0x39 缺少 LEN"; return row; } payloadLength = u16(bytes, 5); dataStart = 7; tail = 7 + payloadLength; expected = payloadLength + 10; }
    if (cmd === 0x40) { payloadLength = bytes[5]; dataStart = 6; tail = 6 + payloadLength; expected = payloadLength + 9; }
    if (cmd === 0x39 && payloadLength > 308) { row.summary = `0x39 载荷超限：${payloadLength} 字节，最多 308 字节`; return row; }
    if (cmd === 0x40 && payloadLength < 19) { row.summary = `0x40 载荷过短：${payloadLength} 字节，至少 19 字节`; return row; }
    if (bytes.length !== expected) { row.summary = `帧长错误：${bytes.length} 字节，应为 ${expected} 字节`; return row; }
    if (bytes[tail] !== 0x55) { row.summary = `尾字节错误：偏移 ${tail} 应为 0x55`; return row; }
    const actual = u16(bytes, tail + 1);
    const calculated = crc16(bytes.slice(0, tail + 1));
    if (actual !== calculated) { row.summary = `CRC 错误：收到 0x${actual.toString(16).toUpperCase().padStart(4, "0")}，应为 0x${calculated.toString(16).toUpperCase().padStart(4, "0")}`; return row; }
    row.valid = true; row.severity = "ok"; row.seq = u16(bytes, 3); row.kind = "request";
    const d = bytes.slice(dataStart, tail);
    const label = commands[cmd] || `未知命令 ${hex(cmd)}`;
    row.summary = `${label} · SEQ ${row.seq}`;
    row.details = `CMD ${hex(cmd)}；CRC 正确`;

    // 4. 解码请求参数。ACK 只表示受理，运动终态由 page3 确认。
    if (cmd === 0x31) row.details += `；轴 ${axis(d[0])}；Home 速度 ${u16(d, 1)} steps/s；加速度 ${u16(d, 3)} steps/s²（0 使用 MCU 默认）`;
    else if (cmd === 0x32 || cmd === 0x33) row.details += `；轴 ${axis(d[0])}；${cmd === 0x32 ? "绝对目标" : "相对位移"} ${i32(d, 1)} STEP；速度 ${u32(d, 5)} steps/s（0 使用 MCU 默认）`;
    else if (cmd === 0x34 || cmd === 0x35 || cmd === 0x40) {
      row.details += `；目标 X=${i24(d, 0)}, Y=${i24(d, 3)}, Z=${i24(d, 6)} STEP；速度 X=${u16(d, 9)}, Y=${u16(d, 11)}, Z=${u16(d, 13)} steps/s`;
      if (cmd === 0x40) row.details += `；启动延时 X=${d[16] * 100}, Y=${d[17] * 100}, Z=${d[18] * 100} ms；TLV ${Math.max(0, d.length - 19)} 字节`;
      else row.details += `；模式 ${d[15] === 0 ? "SEQUENTIAL" : cmd === 0x34 && d[15] === 1 ? "XYZ_SYNC" : `${hex(d[15])}（当前固件会以 CONFIG 拒绝）`}`;
    } else if (cmd === 0x38) { row.requestPage = d[0]; row.details += `；状态页 ${d[0]}`; }
    else if (cmd === 0x39) {
      if (d.length >= 4) row.details += `；runId ${u16(d, 0)}；Phase 数 ${d[2]}；载荷 ${d.length} 字节（每条 19 字节）`;
      if (d.length >= 4 && d.length !== 4 + d[2] * 19) { row.severity = "bad"; row.details += "；Phase 数与载荷长度不一致，MCU 应拒绝"; }
      for (let phase = 0; phase < d[2] && 4 + (phase + 1) * 19 <= d.length; phase++) {
        const offset = 4 + phase * 19;
        row.details += `；第 ${phase + 1} 条：目标 X=${i24(d, offset)}, Y=${i24(d, offset + 3)}, Z=${i24(d, offset + 6)} STEP，X 终速 ${u16(d, offset + 9)} steps/s/加速 ${u16(d, offset + 11) * 10} ms，Y 终速 ${u16(d, offset + 13)} steps/s/加速 ${u16(d, offset + 15) * 10} ms，Z 速度 ${u16(d, offset + 17)} steps/s`;
      }
    } else if (cmd === 0x70) {
      // ACK 的 SEQ 属于原请求；拒绝码与 RobotArmResult 使用不同编号区间。
      row.kind = "ack";
      row.requestCmd = d[0]; row.ack = d[1]; row.resultCode = d[2];
      row.ackLabel = d[1] === 0 ? "ACCEPTED" : d[1] === 1 ? "REJECTED" : `未知(${hex(d[1])})`;
      row.resultLabel = result(d[2]);
      row.severity = d[1] === 1 || d[2] !== 0 ? "bad" : "ok";
      row.summary = `${commands[d[0]] || hex(d[0])} · SEQ ${row.seq} · ${d[1] === 0 ? "已受理" : d[1] === 1 ? "已拒绝" : "未知 ACK 状态"}`;
      row.details = `ACK 状态 ${d[1]}；结果 ${result(d[2])} (${hex(d[2])})。${d[1] === 0 ? "受理不代表机械动作完成。" : "请求未启动。"}`;
    } else if (cmd === 0x71) {
      row.kind = "event"; row.requestCmd = d[0]; row.event = d[1]; row.resultCode = d[2]; row.eventLabel = named(events, d[1]); row.resultLabel = result(d[2]);
      row.severity = (d[1] === 0 || d[1] === 7) && d[2] === 0 ? "ok" : "bad";
      row.summary = `EVENT ${named(events, d[1])} · 原 ${commands[d[0]] || hex(d[0])} SEQ ${row.seq}`;
      row.details = `结果 ${result(d[2])} (${hex(d[2])})；轴 ${axis(d[3])}。当前固件通常通过 page3 返回终态。`;
    } else if (cmd === 0x72) {
      // page1/2 的 D0 属于坐标，必须优先用同 SEQ 的 STATUS 请求确定页码。
      row.kind = "status";
      row.page = expectedStatusPage !== undefined ? expectedStatusPage : ((d[12] === 1 || d[12] === 2) && d[0] <= 5 ? null : (d[0] <= 5 ? d[0] : d[12]));
      if (row.page === 0) {
        row.state = d[1]; row.stateLabel = named(armStates, d[1]); row.errorCode = d[3]; row.resultLabel = result(d[3]); row.operation = d[2];
        row.severity = d[1] === 3 || d[3] !== 0 ? "bad" : "ok";
        row.summary = `状态页 0 · ${named(armStates, d[1])} · ${named(operations, d[2])}`;
        row.details = `错误 ${result(d[3])}；轴 X/Y/Z=${named(axisStates, d[4])}/${named(axisStates, d[5])}/${named(axisStates, d[6])}；已 Home ${flags(d[7], ["X", "Y", "Z"])}；坐标有效 ${flags(d[8], ["X", "Y", "Z"])}；传感器触发 ${flags(d[9], ["S1 X_HOME", "S2 Y_HOME", "S3 Z_HOME"])}；上次结束 ${named(endReasons, d[10])}；Home ${named(homeStates, d[11])}；MoveTo ${named(moveStates, d[12])}；SafeMove ${named(safeStates, d[13])}`;
      } else if (row.page === 1 || row.page === 2) {
        row.summary = `状态页 ${row.page} · ${row.page === 1 ? "当前" : "目标"}坐标`;
        row.details = `X=${i32(d, 0)}, Y=${i32(d, 4)}, Z=${i32(d, 8)} STEP；坐标可信性需结合 page0 的 position_valid 标志`;
      } else if (row.page === 3) {
        row.terminalValid = d[1] === 1;
        if (row.terminalValid) {
          row.requestCmd = d[2]; row.requestSeq = u16(d, 3); row.event = d[6]; row.eventLabel = named(events, d[6]); row.resultCode = d[7]; row.resultLabel = result(d[7]);
          row.severity = (d[6] === 0 || d[6] === 7) && d[7] === 0 ? "ok" : "bad";
          row.summary = `状态页 3 · 原 ${commands[d[2]] || hex(d[2])} SEQ ${row.requestSeq} · ${named(events, d[6])}`;
          row.details = `终态标识 ${hex(d[5])}；结果 ${result(d[7])} (${hex(d[7])})。状态响应自身 SEQ ${row.seq} 仅属于这次查询。`;
        } else { row.summary = "状态页 3 · 尚无终态"; row.details = `查询 SEQ ${row.seq}；不能仅凭无终态推断请求未被 MCU 接收`; }
      } else if (row.page === 4) {
        row.active = d[1] === 1;
        row.summary = `状态页 4 · Phase ${d[1] ? "执行中" : "未执行"}`;
        row.details = d[1] ? `runId ${u16(d, 2)}；当前第 ${d[4]}/${d[5]} 条；含当前剩余 ${d[6]} 条` : "当前没有执行中的 Phase 批次";
      } else if (row.page === 5) {
        row.requestCmd = d[2]; row.requestSeq = u16(d, 3); row.queryState = d[1]; row.queryLabel = named(["无记录", "已受理、终态未生成", "终态可查"], d[1]);
        row.summary = `状态页 5 · ${named(["无记录", "已受理、终态未生成", "终态可查"], d[1])}`;
        row.details = d[1] ? `原请求 ${commands[d[2]] || hex(d[2])} · SEQ ${row.requestSeq}；终态可查不代表成功，需核对 page3` : "无记录不证明请求从未被接收";
      } else if (row.page === null) { row.summary = "状态响应页码无法唯一判断"; row.details = "缺少同 SEQ 的 STATUS 请求，响应 D0 与 D12 均可能是页码；暂不推断整体状态"; }
      else { row.summary = `未知状态页 ${row.page}`; row.details = "无法按当前源码解释该状态页"; }
    }
    return row;
  }

  /**
   * 汇总离线日志的有效帧、错误和最新快照；不把旧日志当作实时设备读取。
   * @param {string} input 用户粘贴的串口日志，可包含非帧业务行。
   * @return {object} 行级结果、错误列表、最近的 page0 快照和请求生命周期。
   */
  function decode(input) {
    const rows = []; const issues = []; const tasks = new Map(); const statusQueries = new Map(); let latestStatus = null;
    // 1. 顺序读取日志并用状态查询 SEQ 消除响应页码歧义。
    input.split(/\r?\n/).forEach((line, index) => {
      let row = parseLine(line, index + 1);
      if (!row) return;
      if (row.valid && row.kind === "status" && statusQueries.has(row.seq)) row = parseLine(line, index + 1, statusQueries.get(row.seq));
      rows.push(row);
      if (!row.valid || row.severity === "bad") issues.push(row);
      if (!row.valid) return;
      if (row.kind === "request" && row.cmd === 0x38) statusQueries.set(row.seq, row.requestPage);
      // 2. 只有有效帧参与请求跟踪；ACK、page5 和 page3 分别代表不同完成阶段。
      if (row.kind === "request" && row.cmd >= 0x30 && row.cmd <= 0x40 && row.cmd !== 0x38) tasks.set(`${row.cmd}:${row.seq}`, { cmd: row.cmd, seq: row.seq, title: row.summary, status: "已发送，未见 ACK", outcome: "pending", time: row.time });
      if (row.kind === "ack") {
        const task = tasks.get(`${row.requestCmd}:${row.seq}`);
        if (task) {
          task.status = row.ack !== 0 ? `ACK 已拒绝：${result(row.resultCode)}` : row.requestCmd === 0x37 ? "清错已受理（仅 ACK）" : row.requestCmd === 0x36 ? "停止指令已受理；原任务终态需看 page3" : "ACK 已受理，未见终态";
          task.outcome = row.ack !== 0 || row.resultCode !== 0 ? "failure" : row.requestCmd === 0x37 ? "success" : "pending";
        }
      }
      if (row.kind === "status" && row.page === 0) latestStatus = row;
      if (row.kind === "status" && row.page === 5 && row.queryState > 0) { const task = tasks.get(`${row.requestCmd}:${row.requestSeq}`); if (task && task.outcome === "pending") task.status = row.queryState === 1 ? "MCU 已受理，未见终态" : "终态可查，需核对 page3"; }
      if ((row.kind === "status" && row.page === 3 && row.terminalValid) || row.kind === "event") {
        const seq = row.kind === "event" ? row.seq : row.requestSeq;
        const task = tasks.get(`${row.requestCmd}:${seq}`);
        if (task) { task.status = `${named(events, row.event)} / ${result(row.resultCode)}`; task.outcome = row.severity === "bad" ? "failure" : "success"; }
      }
    });
    return { rows, issues, latestStatus, tasks: Array.from(tasks.values()) };
  }

  const api = { decode, parseLine, crc16, commandName };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  root.RobotArmLogDecoder = api;
})(typeof window !== "undefined" ? window : globalThis);
