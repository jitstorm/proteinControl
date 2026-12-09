# RobotArm 串口日志解析工具

双击打开 [robotarm_log_viewer.html](robotarm_log_viewer.html)，粘贴 Android `[mcu] >>` / `[mcu] <<` 日志，或选择本地 `.txt`、`.log` 文件，再点“解析日志”。浏览器在本机解析文本，不发送串口指令。

工具按 `User/protocol_v2.c` 和 `User/robot_arm_protocol.c` 的当前格式校验 V2 帧长、尾字节和 CRC16-CCITT-FALSE，解释 `0x30～0x40` 请求、`0x70` ACK、`0x71` 终态语义及 `0x72` 状态页。V1 帧校验 SUM，并解释已核对的 `0x01`、`0x05`、`0x06`、`0x08`、`0x21`；其他 V1 命令只显示原始字段。

“逐帧解释”可组合筛选结果分类、CMD、开始/结束时间、错误码/结果码和具体状态。CMD 选原动作命令时，相关 ACK 与 page3/page5 状态响应也会显示；选 `0x38` 时会显示状态查询及其响应。时间边界均包含，开始时间晚于结束时间表示跨午夜。筛选只改变表格显示，不改变上方的整份日志概览和错误统计。

“已受理”只表示 MCU 接受请求。动作完成需查看同一原 CMD/SEQ 的 page3 终态；page5“终态可查”本身不代表成功。整体机械臂状态取日志最后一条有效 page0 快照，工具不会把离线日志显示成实时设备状态。没有状态查询请求且响应页码存在歧义时，工具会标明无法判断。

回归检查：在仓库根目录分别运行 `node tools/robotarm_log_decoder.test.js` 和 `node tools/robotarm_log_viewer.test.js`。
