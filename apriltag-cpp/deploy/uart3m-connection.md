# ttyS3 / 3M 无线 MAVLink 连接验证

2026-11-20，在当前 RDK X5 与 PX4 间验证无线串口连接。

| 参数 | 值 |
| --- | --- |
| 板卡设备 | `/dev/ttyS3` |
| UART 波特率 | `3000000` |
| 帧格式 | 8N1，无 RTS/CTS |
| MAVLink | 2，无签名 |
| 板端身份 | system 245 / component 191 |
| 飞控身份 | system 1 / component 1，PX4，多旋翼 |
| 飞控报告版本 | 1.17.0 |

15.008 秒的独立链路测试接收 327494 字节和 15 个 PX4 心跳，解码器坏数据计数为0。全部采样心跳的解锁标志为false。

通过 `MAV_CMD_REQUEST_MESSAGE`（command 512，参数148）读取 `AUTOPILOT_VERSION`，收到发给板端245/191的 `COMMAND_ACK result=0`，并收到飞控版本报文，确认上下行链路均可用。定向 PING 未收到对应应答，因此不提供 PING RTT；双向验证依据是版本读取请求及其 ACK/返回报文。

测试仅发送心跳、PING和版本读取请求，未发送解锁、模式切换或姿态/推力指令。

程序现支持 `serial_baud=3000000`，设置串口后回读输入/输出波特率，拒绝不匹配的设置。配置及PTY串口控制回归均覆盖3M。WebUI中开启串口只会发送板端心跳；“启用姿态与推力设定值流”是独立的运行时动作，本次连接测试保持关闭。

实时状态查看 `GET /api/control`：应有 `serial_open=true`、`serial_baud=3000000`、`px4_heartbeat_valid=true`、`enabled=false`、`active=false`。当前控制输出关闭时 `tx_frames` 统计的持续发送为心跳，不表示发送了姿态/推力指令。
