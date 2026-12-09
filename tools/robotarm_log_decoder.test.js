"use strict";

const assert = require("node:assert/strict");
const decoder = require("./robotarm_log_decoder");

/** 构造带真实 CRC 的固定 V2 帧，验证字节序、状态页和请求生命周期。 */
function fixed(cmd, seq, data = []) {
  const body = [0xAA, 0xFE, cmd, seq & 0xFF, seq >> 8, ...Array.from({ length: 16 }, (_, i) => data[i] || 0), 0x55];
  const crc = decoder.crc16(body);
  return [...body, crc & 0xFF, crc >> 8].map(x => x.toString(16).padStart(2, "0")).join("").toUpperCase();
}

/** 构造 0x40 单字节 LEN 帧，覆盖变长请求的边界解析。 */
function delayed(seq, payload) {
  const body = [0xAA, 0xFE, 0x40, seq & 0xFF, seq >> 8, payload.length, ...payload, 0x55];
  const crc = decoder.crc16(body);
  return [...body, crc & 0xFF, crc >> 8].map(x => x.toString(16).padStart(2, "0")).join("").toUpperCase();
}

const statusRequest = fixed(0x38, 9, [1]);
const coordinates = fixed(0x72, 9, [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
const move = fixed(0x32, 10, [0, 100, 0, 0, 0, 0x10, 0x27]);
const ack = fixed(0x70, 10, [0x32, 0, 0]);
const terminal = fixed(0x72, 11, [3, 1, 0x32, 10, 0, 0x71, 0, 0]);
const log = [
  `[12:00:00] [mcu] >> ${statusRequest}`,
  `[12:00:00] [mcu] << ${coordinates}`,
  `[12:00:01] [mcu] >> ${move}`,
  `[12:00:01] [mcu] << ${ack}`,
  `[12:00:02] [mcu] << ${terminal}`
].join("\n");
const result = decoder.decode(log);
assert.equal(result.rows.length, 5);
assert.equal(result.rows[1].page, 1);
assert.match(result.rows[2].details, /绝对目标 100 STEP/);
assert.equal(result.tasks[0].status, "COMPLETED / OK");
assert.equal(result.tasks[0].outcome, "success");
assert.equal(result.latestStatus, null);

const page0Request = fixed(0x38, 13, [0]);
const page0Error = fixed(0x72, 13, [0, 3, 0, 8, 3, 0, 0, 0, 0, 0, 6]);
const errorResult = decoder.decode(`[mcu] >> ${page0Request}\n[mcu] << ${page0Error}`);
assert.match(errorResult.latestStatus.summary, /ERROR/);
assert.match(errorResult.issues[0].details, /HOME_TIMEOUT/);

const home = fixed(0x31, 20, [0, 0x88, 0x13]);
const failedHome = fixed(0x72, 21, [3, 1, 0x31, 20, 0, 0x71, 8, 8]);
const terminalAvailable = fixed(0x72, 22, [5, 2, 0x31, 20]);
const failedResult = decoder.decode(`[mcu] >> ${home}\n[mcu] << ${failedHome}\n[mcu] << ${terminalAvailable}`);
assert.equal(failedResult.tasks[0].outcome, "failure");
assert.equal(failedResult.tasks[0].status, "HOME_FAILED / HOME_TIMEOUT");
assert.equal(failedResult.rows[1].eventLabel, "HOME_FAILED");
assert.equal(failedResult.rows[1].resultLabel, "HOME_TIMEOUT");

const bad = `${ack.slice(0, -2)}00`;
assert.match(decoder.parseLine(`[mcu] << ${bad}`, 1).summary, /CRC 错误/);
const payload = [0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 1, 0, 0, 1, 2, 3];
assert.match(decoder.parseLine(`[mcu] >> ${delayed(12, payload)}`, 1).details, /启动延时 X=100, Y=200, Z=300 ms/);

const v1 = decoder.parseLine("[mcu] << AA21" + "000000000000" + "55CB", 1);
assert.equal(v1.valid, true);
assert.match(v1.summary, /热电偶温度/);
console.log("RobotArm 日志解析测试通过");
