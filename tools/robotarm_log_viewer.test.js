"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const decoder = require("./robotarm_log_decoder");

/** 用最小 DOM 行为执行页面脚本，验证筛选交互与计数，不依赖浏览器或串口。 */
class TestNode {
  constructor() { this.value = ""; this.textContent = ""; this.className = ""; this.children = []; this.listeners = new Map(); }
  append(...nodes) { this.children.push(...nodes); }
  prepend(...nodes) { this.children.unshift(...nodes); }
  replaceChildren(...nodes) { this.children = nodes; }
  addEventListener(name, callback) { this.listeners.set(name, callback); }
  fire(name) { this.listeners.get(name)(); }
}

/**
 * 构造有效固定 V2 帧，确保筛选基于真正解析出的 CMD、结果码和终态。
 * @param {number} cmd 线上命令字。
 * @param {number} seq 请求或响应的序号。
 * @param {number[]} data 固定 16 字节 DATA 的有效前缀。
 * @return {string} 含尾字节和正确 CRC 的完整 HEX 帧。
 */
function fixed(cmd, seq, data = []) {
  const body = [0xAA, 0xFE, cmd, seq & 0xFF, seq >> 8, ...Array.from({ length: 16 }, (_, i) => data[i] || 0), 0x55];
  const crc = decoder.crc16(body);
  return [...body, crc & 0xFF, crc >> 8].map(value => value.toString(16).padStart(2, "0")).join("").toUpperCase();
}

const nodes = new Map();
const document = {
  createElement: () => new TestNode(),
  getElementById(id) {
    if (!nodes.has(id)) { const node = new TestNode(); node.value = ["rowFilter", "cmdFilter", "errorFilter", "statusFilter"].includes(id) ? "all" : ""; nodes.set(id, node); }
    return nodes.get(id);
  }
};
const html = fs.readFileSync(require.resolve("./robotarm_log_viewer.html"), "utf8");
const scriptStart = html.lastIndexOf("<script>") + 8;
const scriptEnd = html.indexOf("</script>", scriptStart);
assert.ok(scriptStart >= 8 && scriptEnd > scriptStart);
vm.runInNewContext(html.slice(scriptStart, scriptEnd), { document, RobotArmLogDecoder: decoder });

const lines = [
  `[23:59:59] [mcu] >> ${fixed(0x31, 20, [0, 0x88, 0x13])}`,
  `[23:59:59] [mcu] << ${fixed(0x70, 20, [0x31, 0, 0])}`,
  `[00:00:01] [mcu] >> ${fixed(0x38, 21, [3])}`,
  `[00:00:01] [mcu] << ${fixed(0x72, 21, [3, 1, 0x31, 20, 0, 0x71, 8, 8])}`,
  `[12:00:00] [mcu] >> ${fixed(0x32, 30, [0, 100, 0, 0, 0, 0x10, 0x27])}`
];
document.getElementById("input").value = lines.join("\n");
document.getElementById("analyze").fire("click");
assert.match(document.getElementById("filterCount").textContent, /^显示 5 \/ 5 条/);

// 原 CMD 筛选同时保留其 ACK 和 page3 终态；状态查询本身仍归 0x38。
document.getElementById("cmdFilter").value = "49";
document.getElementById("cmdFilter").fire("change");
assert.match(document.getElementById("filterCount").textContent, /^显示 3 \/ 5 条/);

document.getElementById("errorFilter").value = "v2:8";
document.getElementById("errorFilter").fire("change");
assert.match(document.getElementById("filterCount").textContent, /^显示 1 \/ 5 条/);
document.getElementById("statusFilter").value = "event:8";
document.getElementById("statusFilter").fire("change");
assert.match(document.getElementById("filterCount").textContent, /^显示 1 \/ 5 条/);

document.getElementById("resetFilters").fire("click");
document.getElementById("timeStart").value = "23:59:59";
document.getElementById("timeEnd").value = "00:00:01";
document.getElementById("timeEnd").fire("change");
assert.match(document.getElementById("filterCount").textContent, /^显示 4 \/ 5 条/);
console.log("RobotArm 日志页面组合筛选测试通过");
