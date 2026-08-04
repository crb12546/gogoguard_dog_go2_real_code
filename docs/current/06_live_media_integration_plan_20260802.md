# Go2 实时音视频接入详细方案

> 状态：实时 WSS 部分仍为设计；共用相机后端已切换并真机验收 Z-1Pro。
> 日期：2026-08-02。
> 输入契约：`/Users/mac/Downloads/机器狗端对接规范-v1.md`、`/Users/mac/Downloads/机器狗端对接规范-v2-实时音视频.md`。
> 现役代码基线：以本文开始实施时实际工作树为准；当前正有其他开发并行进行，因此本文不预设当前行号在实施时仍保持不变。

---

## 1. 结论和设计边界

这件事技术上可行，而且不需要把现有 SaaS 通信全部改成 WebSocket。

正确边界是：

1. v1 心跳、20 秒 MP4 上传和命令回执继续运行，接口和语义不变。
2. v1 心跳响应仍然是命令入口；平台通过它下发 `start_live` 和 `stop_live`。
3. 狗收到 `start_live` 后主动连接平台 `wss://gogoguard.cn/api/v1/robot/live`。
4. 新的 WSS 只承载实时 JPEG、上行 PCM、下行 PCM 和实时会话控制帧。
5. 实时通道必须是独立 systemd 服务。它崩溃、断网、相机失败或音频失败时，v1 链路和运动安全链不得被阻塞、重启或降级。
6. 实时通道不得参与运动控制，不得直接发布 ROS 运动指令，不得因断网触发任何移动。

本方案不做以下事情：

- 不将 20 秒 MP4 留档替换为实时帧。
- 不将命令轮询替换为 WebSocket 命令通道。
- 不让平台通过机器狗当前 IP 主动回连。
- 不在狗端运行 AI 模型、识别逻辑或告警规则。
- 不在本轮重构现有 3000 多行 SaaS agent 和巡检编排链。

---

## 2. 动态 IP 和网络模型

### 2.1 平台不需要知道狗的可回连 IP

最终网络模型是纯出站连接：

```text
机器狗 Orin
  ├─ HTTPS POST  ────────────────────► gogoguard.cn:443  (v1)
  ├─ HTTPS multipart ───────────────► gogoguard.cn:443  (v1)
  └─ WSS client connection ────────────► gogoguard.cn:443  (v2)
```

因此：

- Wi-Fi DHCP 地址每次开机变化不影响。
- 4G 出口地址变化不影响。
- 处于运营商 CGNAT 后不影响。
- 平台可以把 socket 实际来源 IP 记为诊断信息，但不能依赖它回连。
- 心跳现有 `diagnostics.network.addresses` 可继续保留，它只用于现场排错。

### 2.2 Z1 Pro 的局域网地址是另一件事

Z1 Pro 已确认使用 `rtsp://192.168.144.108/`。它通过 Orin 的 `eth0` 和 `192.168.144.100/24` 局部地址通信，不是 `/dev/video*` 设备；这条现场内网和平台如何联系狗无关。2026-08-02 真机验证得到 H.264、1920×1080、30fps，RTSP 554 和 GCU 2332 均可达。

明日接入 Z1 Pro 时必须检查：

1. 相机网卡只安装 `192.168.144.0/24` 局部路由，不得抢占 Orin 默认路由。
2. `ip route get 39.96.37.187` 和 `ip route get <gogoguard.cn 解析地址>` 仍须指向 4G/Wi-Fi 出口。
3. `192.168.144.108:554` 仅绑定到 Z1 Pro 所在网卡。
4. 插拔 Z1 Pro 不得导致 SaaS 心跳出口改变或 DNS 失效。

---

## 3. 已有能力与缺口

### 3.1 可直接复用

| 能力 | 现状 | 复用方式 |
|---|---|---|
| SaaS 身份 | 已有 `GO2_ROBOT_ID` | WSS `hello.robotId` 与 v1 使用同一个值 |
| 命令领取 | 目标代码 0.25 秒取令，5 秒刷新完整状态；网络故障最多退避到 10 秒 | 在现有命令分发层增加两个无运动副作用的 action；真狗切换后复用快速取令 |
| 命令去重 | 已持久化 seen command ID | `start_live`/`stop_live` 继续使用同一机制 |
| 命令回执 | 已有 `/robot/command/result` 和 outbox | 对接结果不建新接口 |
| 时钟门禁 | 已有开机等待有效时钟的脚本 | live 服务复用，但增加与平台时差诊断 |
| 内置相机 | Unitree SDK `VideoClient.GetImageSample()` 能返回 JPEG | 作为 Z1 Pro 的备用后端 |
| Z1 Pro 录像 | 已有 RTSP/H.264 录 MP4 脚本 | live 服务新建独立 RTSP 读者抽帧 |
| 进程托管 | 已使用 systemd 和无限重启 | 新增一个完全独立的 live 服务 |

### 3.2 必须新增

1. `start_live`/`stop_live` 命令解析、参数校验和幂等状态切换。
2. 独立 WSS 客户端，包含 `hello`、`hello_ok`、ping/pong、二进制帧和重连。
3. 限容量、音频优先的媒体队列。
4. Z1 Pro RTSP 到 480P JPEG 的低延迟管线。
5. 麦克风采集、重采样为 16 kHz/mono/S16LE 和 40 ms 分块。
6. 持续打开的扬声器播放管线，不得每个块都重新打开设备。
7. `stop_audio` 低延迟打断、清空缓冲和播放设复位。
8. 可观测的 live 状态、统计、错误和能力上报。
9. 一套假 WebSocket 服务器和不依赖真狗的协议测试。

### 3.3 真机才能回答的问题

1. Z1 Pro 是否允许两个 RTSP 客户端同时读取。
2. 内置 Unitree `VideoClient` 是否允许 v1 录像和 live 双客户端并发。
3. Z1 Pro 是否带可用麦克风，音频是否在 RTSP 中，以及它的编码/采样率。
4. Orin/Go2 上的实际麦克风和扬声器设备路径。
5. 扬声器播放时麦克风收到的回声程度，以及是否有硬件 AEC。
6. 巡检全链、v1 MP4 录制/上传和 live 同时运行时的 CPU、GPU、内存、磁盘和上行带宽。

---

## 4. 目标进程架构

```text
go2-saas-command.service                    已有，v1 保底
  │
  ├─ HTTP heartbeat 领到 start_live / stop_live
  ├─ 只校验参数、原子写 desired state
  └─ HTTP command/result 回执

/run/go2-live-media/desired.json           轻量控制面，不含媒体
  │
  ▼
go2-live-media.service                     新增，独立故障域
  ├─ desired-state watcher
  ├─ WSS session/state machine
  ├─ video producer
  ├─ audio capture producer
  ├─ single prioritized sender
  ├─ WSS receiver
  ├─ audio playback worker
  └─ atomic status/metrics writer

go2-saas-video.service                     已有，v1 保底
  └─ 独立继续生成和上传 20s MP4
```

### 4.1 为什么不在 `go2_saas_agent.py` 里直接跑 WebSocket

命令循环必须保持快速和可预测。它不能：

- 等待 WSS 握手；
- 等待相机或麦克风；
- 承载媒体缓冲；
- 被平台下行音频阻塞；
- 因 WebSocket 库崩溃而退出。

命令循环对 live 的唯一职责是变更“平台想要 live 开还是关”的 desired state。

### 4.2 为什么使用运行时状态而不是永久配置

`start_live` 表示当前会话意图，不是永久设备配置。建议 desired state 放在 `/run/go2-live-media/desired.json`：

- live 子进程崩溃后，同一次开机内的 desired state 仍可恢复；
- 整机重启后默认为 off，避免无新命令就自动开启摄像头/麦克风；
- 平台如仍要求 live，应在新的心跳中再次下发幂等 `start_live`。

systemd 服务可使用 `RuntimeDirectory=go2-live-media` 和 `RuntimeDirectoryPreserve=restart`，使状态在服务崩溃重启时保留，但在整机重启后清除。

### 4.3 desired state 建议格式

```json
{
  "schema": 1,
  "desired": "on",
  "robotId": "bangguard_zh",
  "url": "wss://gogoguard.cn/api/v1/robot/live",
  "frameRate": 1.0,
  "jpegQuality": 70,
  "commandId": "33",
  "updatedAtMs": 1785599392000
}
```

写入要求：

1. 先在同目录写临时文件。
2. `flush` 后用 `os.replace()` 原子替换。
3. 不允许 shell 字符串拼接参数。
4. live 服务必须忽略 schema 错误、超大文件或非本机用户可信写入的文件。
5. `stop_live` 写入 `desired: "off"`，而不是通过 `pkill` 猜测进程。

---

## 5. live 状态机

### 5.1 状态

| 状态 | 含义 |
|---|---|
| `OFF` | desired=off，不打开相机/麦克风/扬声器，不建连 |
| `WAIT_TIME` | desired=on，但系统时钟未通过门禁 |
| `PROBING` | 短时检测本地媒体能力，生成真实 `caps` |
| `CONNECTING` | 正在建立 TLS/WebSocket |
| `WAIT_HELLO_OK` | 已发 `hello`，但尚未获得平台许可 |
| `STREAMING` | 接收和发送工作线程已运行 |
| `BACKOFF` | 会话失败，等待 1/2/4/8/16/30 秒后重连 |
| `STOPPING` | 收到 stop，中止采集、清空队列、关闭 socket 和播放设备 |

### 5.2 主要转移

```text
OFF --start_live--> WAIT_TIME/PROBING --> CONNECTING --> WAIT_HELLO_OK --> STREAMING
                                               |              |              |
                                               +----error-----+------error---+
                                                              |
                                                           BACKOFF
                                                              |
                                                        timer / desired=on
                                                              |
                                                          CONNECTING

Any state --stop_live--> STOPPING --> OFF
```

### 5.3 幂等和重配置

- `OFF` 中重复 `stop_live`：成功，不做额外操作。
- `STREAMING` 中重复相同 `start_live`：成功，不重连。
- `STREAMING` 中收到新帧率/质量：就地更新，不重连。
- `STREAMING` 中收到新 URL 或 robotId：安全关闭旧会话后重连。
- `BACKOFF` 中收到 `stop_live`：立即取消等待并进入 `OFF`。
- 服务崩溃后 systemd 重启：若同一次开机的 desired=on，恢复重连；不恢复任何旧音频/视频缓冲。

---

## 6. WebSocket 协议实现

### 6.1 连接流程

1. 从受信 desired state 读取 URL、robotId 和媒体参数。
2. 检查 URL 安全策略。
3. 使用系统 CA 验证 `gogoguard.cn` TLS 证书。
4. 建立 WebSocket，限制握手和读写超时。
5. 发送 `hello` 文本帧。
6. 最多等待约 5 秒获得 `hello_ok`。
7. 仅在 `hello_ok` 后打开或放行媒体生产者。
8. 每 15 秒发 RFC WebSocket ping，记录 pong 延迟。
9. 连接关闭、ping 超时、读写错误或平台 `error` 均进入退避重连。

### 6.2 `hello`

```json
{
  "type": "hello",
  "robotId": "bangguard_zh",
  "ts": 1785599392000,
  "caps": {
    "audioIn": true,
    "audioOut": true,
    "video": true
  }
}
```

`caps` 必须来自本次会话前的真实探测：

- 相机探测失败，`video=false`。
- 麦克风打开或读取失败，`audioIn=false`。
- 扬声器打开或写入测试失败，`audioOut=false`。
- 不得用全黑 JPEG 或全零 PCM 假装能力正常。

### 6.3 上行视频帧

编码必须严格为：

```text
byte 0       : 0x01
byte 1..8    : Unix 毫秒，big-endian uint64，采集时刻
byte 9..end  : 完整 JPEG
```

实现应等价于：

```python
frame = struct.pack(">BQ", 0x01, captured_at_ms) + jpeg_bytes
```

发送前校验：

- JPEG SOI/EOI 存在。
- 默认分辨率 854×480；若设备不便利支持则使用 640×480。
- 默认 quality=70。
- 目标小于 100 KiB，硬限制 256 KiB。
- 超过 256 KiB 时先降质量/缩尺寸重编码；仍超限则丢弃并记录指标，不得发给平台。

### 6.4 上行音频帧

```text
byte 0       : 0x02
byte 1..8    : Unix 毫秒，big-endian uint64，该 PCM 块首采样时刻
byte 9..end  : 16 kHz / mono / signed 16-bit little-endian raw PCM
```

40 ms 块的硬性数值：

- 640 个采样。
- 每采样 2 字节。
- payload 必须是 1280 字节。
- 每秒 25 个音频块。
- 纯 PCM 带宽约 32,000 B/s，不包括 WebSocket/TLS 开销。

时间戳不能用“发送时间”替代“采集时间”。

### 6.5 下行音频

平台下行格式是：

```text
byte 0       : 0x81
byte 1..end  : 16 kHz / mono / signed 16-bit little-endian raw PCM
```

解析器要求：

- 空 payload 直接忽略并记录协议错误。
- payload 字节数必须是 2 的倍数。
- 对单帧设置合理硬上限，避免服务端错误导致内存激增。
- 收到后立即放入小型播放队列，不得等待完整语句。

### 6.6 文本控制帧

| 类型 | 处理 |
|---|---|
| `hello_ok` | 从 `WAIT_HELLO_OK` 进入 `STREAMING` |
| `error` | 记录经脱敏的 msg，关闭并退避重连 |
| `stop_audio` | 立即打断播放，原子清空队列，重置播放管线 |
| `config` | 校验范围后更新 frameRate/jpegQuality，不重连 |
| 未知 type | 忽略并限频告警，不因兼容字段致命退出 |

文本 JSON 帧必须设置尺寸上限、类型检查和数值范围检查。

---

## 7. 发送队列和延迟策略

### 7.1 一个 socket 只能有一个发送者

相机线程和麦克风线程不得并发调用 WebSocket `send`。应由单一 sender 线程串行写 socket，以保证帧边界和断线行为可控。

### 7.2 双队列模型

```text
audio queue: 有界 FIFO，最高优先级
video slot : 容量 1，新帧原子覆盖旧帧
```

sender 每次选择：

1. 若 audio queue 非空，发最旧音频块。
2. 只有 audio queue 为空时，才发当前最新视频帧。
3. 不保留旧视频，因为实时系统中旧帧比丢帧更糟糕。

### 7.3 “绝不丢音频”的工程边界

无网或实际带宽低于 32 KB/s 时，任何实现都不可能永久做到“不丢、不阻塞、仍实时”。不得用无界队列伪装满足契约。

建议的确定性策略：

- 音频队列只缓冲短时抖动，建议上限 0.5–1.0 秒，最终数值由真机延迟测试决定。
- 队列超限或最旧音频年龄超过阈值时，主动判定会话失效并重连，不再发送过时语音。
- 在状态中记录 `audioDiscontinuities`，不隐藏中断。
- 需向平台确认是否增加 `audio_discontinuity` 文本帧，便于上游模型重置语音边界。

### 7.4 下行播放队列

- 保持小型抖动缓冲，初值可为 80–160 ms，真机调整。
- 上限不宜超过数百毫秒；队列越长，对话越不实时。
- `stop_audio` 必须使用高优先级控制通路，不得排在 PCM 队列后面。
- 清空 Python 队列不等于停止 ALSA/GStreamer 内部缓冲，必须同时 flush/drop 设备管线。

---

## 8. 视频后端设计

### 8.1 统一抽象

live agent 只依赖一个窄接口：

```text
probe() -> capability/result
start(frame_rate, jpeg_quality, width, height)
next_frame(timeout) -> captured_at_ms, jpeg_bytes
reconfigure(frame_rate, jpeg_quality)
stop()
```

后端根据已有 `GO2_CAMERA_SOURCE` 选择 `z1pro` 或 `unitree_builtin`，不再引入第二套相机选择配置。

### 8.2 Z1 Pro 首选路径

Z1 Pro 的 v1 录像使用 RTSP/H.264 直接封装 MP4，不解码。live 需要 JPEG，因此新建独立低延迟管线：

```text
rtspsrc protocols=tcp latency=<measured>
  -> rtph264depay
  -> h264parse
  -> NVIDIA hardware decoder
  -> videorate/drop
  -> scale to 854x480 or 640x480
  -> jpegenc quality=<config>
  -> appsink/live-agent
```

实施决策顺序：

1. **先验证 Z1 Pro 双 RTSP 客户端。** 若支持，v1 和 v2 各自拥有读者，故障隔离最清晰。
2. 若只支持单客户端，暂停 live 实施并做专项设计，不得临时让 v1 依赖尚未验证的 live 进程。
3. 单路采集后 `tee` 给 MP4/live 虽节省连接，但会让一个采集进程成为 v1/v2 共同故障点，只能在有独立监护、回退和长稳测试后采用。

要记录的 Z1 Pro 实测数据：

- DESCRIBE/SETUP/PLAY 首帧时间。
- 源编码、分辨率、帧率和关键帧间隔。
- 双客户端稳定性。
- RTSP TCP 丢线、重插网线后的恢复时间。
- 抽帧 JPEG 的 P50/P95 尺寸。
- 相机时间戳可用性；若不可用，以 Orin 收到解码帧的单调映射时间作为采集时间近似。

### 8.3 Unitree 内置相机备用路径

现有 C++ helper 已能获得 JPEG。live 后端应以目标帧率直接调用 `GetImageSample()`，不需先编 H.264 再解码。

仍然必须检验：

- 原始 JPEG 尺寸和分辨率是否符合平台硬限制。
- 是否需要解码、缩放和重编码。
- 两个 `VideoClient` 能否并发。
- live 读取卡死时能否被超时和进程边界回收。

### 8.4 相机失败的降级

- 会话开始前失败：`caps.video=false`，音频能力正常时允许纯音频会话。
- 流中连续失败：发受限频的 JSON error/diagnostic（需平台确认格式），重建本地视频管线。
- 不得因视频失败中断正常音频。
- 不得为了恢复 live 视频而 kill v1 录像进程。

---

## 9. 音频后端设计

### 9.1 真机探测顺序

只读探测先于开发：

1. `arecord -l`、`aplay -l`、`/proc/asound/cards`、`/proc/asound/pcm`。
2. PipeWire/PulseAudio 源和 sink（如安装）。
3. Z1 Pro RTSP SDP 中是否存在音频 track。
4. 本机 Unitree SDK/DDS 是否有音频采集或播放 API。
5. 每个候选设备支持的格式、采样率、通道数和硬件缓冲。

探测不得播放大音量测试音；首次播放必须现场人员确认音量和环境。

### 9.2 ALSA 路径（若可用）

采集管线语义：

```text
ALSA capture
  -> channel conversion to mono
  -> resample to 16000 Hz
  -> signed S16LE
  -> exact 40 ms / 1280-byte chunks
  -> timestamp at first sample
```

播放管线语义：

```text
bounded PCM queue
  -> persistent ALSA playback handle
  -> 16000 Hz / mono / S16LE
```

无论使用 GStreamer、ALSA Python 绑定或独立 helper，都必须保持设备长开，避免每 40 ms 重启进程/设备。

### 9.3 Z1 Pro 音频路径（若 RTSP 提供）

若 SDP 有音频 track，需确认编码。解码后仍统一转为 16 kHz/mono/S16LE。不得假设 RTSP 音频天然符合平台 PCM 规格。

若 Z1 Pro 只提供麦克风不提供扬声器，允许采集使用 Z1 Pro，播放使用 Go2/Orin；但需实测两者空间距离对回声的影响。

### 9.4 回声是对话成败的独立门禁

WebSocket 通了不等于对话可用。扬声器播放的平台语音如被麦克风重新上传，模型可能听见自己、误判用户打断或形成回路。

决策顺序：

1. 首选硬件/SDK 已有 AEC。
2. 其次验证系统是否有可用的 WebRTC/GStreamer AEC 元件，并在真机上测量 ERLE、残留回声和 CPU。
3. 若没有可用 AEC，必须和平台确认半双工策略和协议；不得自行上传假静音来满足“连续音频”外观。
4. 在 AEC/半双工未验证前，可验收“上行收音”和“下行播放”各自功能，但不宣布全双工对话通过。

---

## 10. 命令接入设计

### 10.1 新 action

```text
start_live
stop_live
```

它们应是“媒体控制命令”，不应加入任何会执行运动 shell 的映射。

### 10.2 `start_live` 参数规则

| 参数 | 缺省 | 校验 |
|---|---:|---|
| `url` | `wss://gogoguard.cn/api/v1/robot/live` | 必须是 `wss`，主机/端口/路径需匹配 allowlist |
| `frameRate` | `1.0` | 数值、有限、大于 0；设备保护上限由配置确定 |
| `jpegQuality` | `70` | 整数或可安全取整的数值，夹紧到安全范围 |

参数不得被直接嵌入 shell 命令。相机管线应使用 argv 数组或受控 API。

### 10.3 URL 不能无条件信任

平台命令可以传 URL，这也意味着一条被篡改的命令可以要求狗把摄像头和麦克风推到任意服务器。必须有 allowlist：

- 生产默认只允许 `gogoguard.cn:443`和约定路径。
- 不允许 URL userinfo、fragment、非 WSS scheme 或未授权端口。
- IP 直连只能在明确的现场实验开关下使用，且不应进入正式部署默认值。

### 10.4 命令回执语义

规范没有定义回执是“已接受 desired state”还是“已收到 hello_ok”。建议明确为：

- `start_live` 参数合法且 desired state 原子写入成功：回执 `ok=true`，`msg="live requested"`。
- WSS 当下连不上不应让该命令重复执行，因为后台会持续重连。
- 实际 `STREAMING`/错误状态通过 live status 和心跳诊断告知平台。
- `stop_live` 在 desired=off 写入成功后回执 `ok=true`；服务应快速响应，但命令线程不应因音频设备关闭卡住。

若平台 UI 必须把“命令接受”和“流已建立”展示为两个状态，需在联调前补充平台契约。

### 10.5 5 秒验收的取令冲突已在目标代码解除

旧 v1 的 5 秒命令轮询会吃完 `start_live` 的全部建连预算。目标代码已将命令请求与 ROS/进程/网络完整状态采集拆开：正常网络下每 0.25 秒取令，重状态在独立进程中每 5 秒刷新，失败时指数退避。

因此验收仍应分成两段记录：平台创建命令到狗收到，以及狗收到到 `hello_ok`。这项修改尚未部署到已关机的真狗，需在真机联调时证明，不能只凭配置声称达标。

---

## 11. TLS、身份和隐私

### 11.1 正式环境必须用域名验证证书

正式地址必须为 `wss://gogoguard.cn/...`，使用系统 CA 严格验证证书和主机名。

规范中“使用 IP 时关闭 TLS 校验”只能视为受控临时联调办法，不能进入默认配置或量产服务。实时相机和麦克风比普通心跳更敏感，TLS 校验不应是默认可关闭的。

### 11.2 仅 `robotId` 不构成认证

v2 规范当前要求 query 中放 `robotId`且不需要令牌。这只能识别，不能证明连接者真是该机器狗。

上线前建议平台至少提供以下一种：

- WebSocket HTTP Upgrade 的 `Authorization: Bearer <device-token>`；
- 独立 `X-Device-Token`；
- 短时有效、一次性的签名 live URL；
- 设备客户端证书（mTLS，实施成本更高）。

令牌不应放在 URL query 中，避免出现在反向代理、访问日志和错误报告里。

### 11.3 媒体数据处理

- live JPEG/PCM 默认只存在于有界内存队列，不落盘。
- 日志不得打印媒体内容、认证令牌或完整签名 URL。
- 崩溃转储如可能包含媒体缓冲，生产服务应禁用 core dump 或建立严格访问控制。
- 仅在显式 `start_live` 后打开麦克风/相机；整机重启后不无条件恢复。

---

## 12. 资源和 v1 隔离

### 12.1 隔离原则

- live 使用独立 systemd service、PID、日志和重启策略。
- live 不导入 ROS，除非后续有明确且已测试的位姿需求；当前协议不需要。
- live 不访问运动门禁、UDP 运动桥或 Unitree SportClient。
- live 不得 kill/restart `go2-saas-command`、`go2-saas-video`、FAST-LIO 或巡检进程。
- live 运算优先级低于定位和安全控制，但音频线程不应因过度 `nice` 发生明显断流。数值需从真机性能数据决定，不先写死。

### 12.2 带宽竞争

v1 MP4 上传可能短时占满 4G 上行，单靠 CPU nice/ionice 不能解决网络竞争。live 应记录：

- WSS 每帧发送耗时。
- 音频队列深度和最旧块年龄。
- 视频覆盖/丢弃数。
- ping RTT 和重连次数。
- 实际每秒上行字节。

降级顺序固定为：

1. 丢弃旧视频。
2. 降低 live 视频帧率，但不低于和平台约定的安全下限。
3. 降低 JPEG 质量/分辨率。
4. 保护音频低延迟。
5. 实在无法保持实时音频时断开重连并显式记录中断，不无界缓冲。

### 12.3 资源保护

systemd 建议配置但不在未测量前随意写死限额：

- `Restart=always`，`RestartSec` 只保护进程崩溃；网络重连退避由程序内部处理。
- 有限的 `LimitNOFILE`。
- 关闭或受限的 core dump。
- 经真机测量后考虑 `MemoryMax`、`CPUWeight`、`IOWeight`、`Nice`。
- `KillSignal=SIGTERM` 和有限 `TimeoutStopSec`，确保 stop 不挂死。

---

## 13. 时钟

### 13.1 两道门禁

1. **粗门禁**：Unix 时间必须大于项目已有的最小有效年份，阻止 1970 数据。
2. **精门禁**：需确认 NTP/chrony/timesyncd 已同步，并在可能时通过平台 `hello_ok` 服务端时间或 HTTP Date 头计算偏差。

只判断“年份不是 1970”不足以满足 ±5 秒的协议门禁。

### 13.2 时间戳生成

- 用单调时钟调度采集周期，防止 NTP 调整使 sleep 周期紊乱。
- 用校正后的 wall clock 生成 Unix 毫秒。
- 将时间戳在采集边界立即附加到帧，不在 sender 线程中事后补时间。

---

## 14. 可观测性

### 14.1 原子状态文件

建议实时写入 `/run/go2-live-media/status.json`：

```json
{
  "schema": 1,
  "desired": "on",
  "state": "STREAMING",
  "robotId": "bangguard_zh",
  "connectedAt": "2026-08-02T10:00:00+0800",
  "lastVideoAtMs": 1785599392000,
  "lastAudioAtMs": 1785599392040,
  "lastDownlinkAudioAtMs": 1785599392100,
  "caps": {"video": true, "audioIn": true, "audioOut": true},
  "video": {"fps": 1.0, "sent": 120, "replaced": 3, "oversizeDropped": 0},
  "audio": {"chunksSent": 3000, "queueMs": 40, "discontinuities": 0},
  "ws": {"reconnects": 0, "pingRttMs": 42, "lastError": ""}
}
```

心跳可选地在 `diagnostics.live` 中读取一份小型摘要。这是加性诊断字段，不改变 v1 心跳已有字段。

### 14.2 日志

日志应为结构化单行事件，至少包含：

- 状态转移。
- 经脱敏的连接错误和 close code。
- 媒体能力探测结果。
- 每分钟汇总的帧率、字节数、队列、丢帧和重连数。
- `stop_audio` 收到到实际停播的耗时。

不应每 40 ms 打印一条音频日志，否则日志 I/O 本身就会影响实时性。

---

## 15. 建议文件级施工清单

> 这是实施时的目标清单，不表示本轮已创建这些文件。开始施工前先根据另一个 AI 的最终差异重新定位模块边界。

### 15.1 新增

| 建议路径 | 职责 |
|---|---|
| `scripts/go2_live_media_agent.py` | 进程入口、desired watcher、状态机、生命周期 |
| `scripts/go2_live_protocol.py` | 纯函数：帧打包/解包、JSON 校验、参数夹紧 |
| `scripts/go2_live_state.py` | desired/status 原子读写，可被 SaaS agent 和 live agent 共用 |
| `scripts/go2_live_video.py` | Z1 Pro/Unitree 视频后端抽象 |
| `scripts/go2_live_audio.py` | 采集、重采样、分块、播放和 stop_audio |
| `scripts/probe_live_media.sh` | 只读硬件/网络/媒体探测，不开启运动链 |
| `systemd/go2-live-media.service` | 独立托管、重启、日志和运行时目录 |
| `config/live_media.env.example` | 非敏感默认值、allowlist、队列和设备选择说明 |
| `tests/test_live_protocol.py` | 精确字节协议测试 |
| `tests/test_live_state_machine.py` | 状态转移、重连、stop 打断 |
| `tests/test_live_queues.py` | 音频优先、视频 latest-only、有界队列 |
| `tests/test_live_commands.py` | start/stop 参数、幂等、原子状态写入 |
| `tests/fake_live_server.py` | 本地 TLS/WS 或可测试假服务端 |

模块数量可以在实施时根据现有重构结果合并，但“协议纯函数”、“媒体设备”和“进程生命周期”三层不应混成一个大函数。

### 15.2 有限修改

| 现有文件 | 只允许的 live 相关变更 |
|---|---|
| `scripts/go2_saas_agent.py` 或其重构后的命令模块 | 识别 start/stop，调用状态层，不导入 WebSocket/媒体库 |
| `scripts/install_saas_autostart.sh` 或后继安装器 | 安装/启用新服务，但新服务默认处于 `OFF` |
| `config/camera.env` | 继续作为唯一相机后端选择真源，不复制配置 |
| `README.md` | 实施和验收后才补运维说明，未部署前不宣称可用 |

### 15.3 依赖

Python 3.8 标准库不包含 WebSocket client。不建议手写 WebSocket/TLS 协议。应选一个经 Orin Python 3.8 真实验证的库，并：

1. 固定精确版本。
2. 保存 aarch64/Python 3.8 可安装的离线 wheel 或可复现源码包。
3. 记录 SHA-256、许可证和依赖树。
4. 在开发机和 Orin 都跑协议测试。
5. 不在生产狗现场临时 `pip install` 未锁版的最新包。

GStreamer/ALSA 尽量使用现场已有系统库和 NVIDIA 硬件元件，但需把现场版本和插件清单收入交付证据。

---

## 16. 测试设计

### 16.1 不依赖硬件的单元测试

1. 视频帧首字节、8 字节大端时间戳和 JPEG payload 精确相等。
2. 音频帧 40 ms payload 精确为 1280 字节。
3. 下行 `0x81` 解包拒绝奇数字节 PCM。
4. `config` 的类型错误、NaN、无穷、越界值和额外字段。
5. URL allowlist 拒绝 `ws://`、恶意主机、userinfo、异常端口和伪装子域名。
6. desired state 临时文件和原子替换。
7. 重复 start/stop 幂等。
8. 音频队列始终比视频优先。
9. 视频 slot 始终只保留最新帧。
10. stop 能在 backoff、connect、hello wait 和 streaming 任一状态及时取消。
11. 退避序列为 1/2/4/8/16/30/30，实际建议加小幅随机抖动避免多狗同时重连。
12. 时钟未通过门禁时不发媒体。

### 16.2 假服务器集成测试

假服务器必须能脚本化模拟：

- 正常 `hello_ok`。
- `hello` 超时。
- 未注册 `error`。
- 连接中途 close。
- 120 分钟服务端主动断开（测试用缩短时间）。
- 动态 `config`。
- 分块下行 PCM。
- 播放中 `stop_audio`。
- 非法 JSON、超大帧和未知消息。
- 慢读，以验证音频队列和视频覆盖。

### 16.3 真机静态测试

不启动雷达、FAST-LIO 和运动链：

1. 确认 Z1 Pro 网络和默认路由。
2. 录制一个 v1 20 秒 MP4，检查时间、完整性和尺寸。
3. 另开 RTSP 客户端，保持 30 分钟，验证 v1 录制未受影响。
4. 取样 1 fps JPEG，检查规格和大小分布。
5. 探测录音，生成短 PCM 样本并人工听检，不上传敏感环境。
6. 低音量播放已知 PCM，测量首音延迟。
7. 同时收录和播放，评估回声。
8. 完成 30 分钟上行和下行静态稳定测试。

### 16.4 故障注入

- 拔掉外网 30 秒后恢复。
- 拔掉 Z1 Pro 网线后恢复。
- 杀掉 live agent，验证 systemd 自恢复且 desired state 保留。
- 杀掉/卡住本地媒体 helper，验证父进程回收。
- 让假服务器慢读和断开。
- 在播放队列有数据时发 `stop_audio`。
- 同时进行 v1 MP4 上传，观察 WSS 和 v1 结果。
- 把系统时间差模拟为超过 ±5 秒（仅在安全测试环境，不直接破坏生产狗时钟）。

### 16.5 巡检并行测试

只有静态测试通过后才进入。依旧需要安全人员、物理急停和低速场地。

必须记录：

- FAST-LIO 输出频率和延迟。
- 安全节点点云/指令新鲜度。
- CPU 分核、GPU、内存、交换、温度和降频。
- v1 心跳成功率、MP4 连续性和 outbox 增长。
- live 帧率、音频中断、重连和延迟。
- 巡检控制周期是否恶化。

任一运动安全指标恶化时，先停 live 而不是放宽安全门禁。

---

## 17. 验收口径

| 规范项 | 工程口径 | 证据 |
|---|---|---|
| start_live 后建连 | 从狗收到命令起 5 秒内 `hello_ok` | command log + monotonic timestamps + server log |
| 30 分钟稳定 | 实际视频帧率在目标 ±10%，音频无未记录缺口 | client/server 计数对账 |
| 下行语音 500 ms | 从客户端收到首 PCM 字节到设备开始播放；平台生成延迟单列 | 播放底层时间戳+录音对照 |
| stop_audio 200 ms | 从收到文本帧到设备停止出声 | 客户端事件+外部录音 |
| 拔网恢复 | desired 保持 on，按退避恢复，v1 无进程崩溃/丢文件 | systemd/journal + v1 对账 |
| 时钟 | 实测与可信时源偏差 <2 s，超过协议阈值时不推流 | sync status + server comparison |
| 杀进程 | live 自恢复，v1 的 PID/请求/文件连续 | before/after snapshot |
| 资源 | 给出静态、live、巡检+live 三组 P50/P95/最大值 | 性能报告 |

额外必须通过：

- TLS 证书严格验证。
- URL allowlist 有效。
- 所有队列有界。
- 没有任何新路径能发送运动命令。
- 视频/音频线程挂死不会挂死 SaaS command loop。
- 未找到硬件能力时 `caps` 如实降级。

---

## 18. 分阶段实施顺序

### 阶段 0：等待并行开发收口

1. 记录另一个 AI 最终修改的 commit/文件清单。
2. 重新读取最终 `go2_saas_agent.py`、相机脚本、安装器和测试。
3. 运行现有测试建立新基线。
4. 只在基线无断裂后开始 live 开发。

### 阶段 1：明日 Z1 Pro/音频只读探测

1. 网络、路由、RTSP SDP、视频参数。
2. 单客户端和双客户端 30 分钟稳定性。
3. ALSA/SDK 麦克风和扬声器清单。
4. 生成一份探测报告，不部署 live 服务。

### 阶段 2：协议核心和假服务器

1. 先写协议纯函数和单元测试。
2. 完成 desired state 和状态机测试。
3. 用假服务器跑通 hello/config/reconnect/stop_audio。
4. 此阶段不连真相机、不改 SaaS 命令。

### 阶段 3：仅视频上行

1. 先接 Z1 Pro 后端。
2. 跑通平台或 staging 的 JPEG 接收。
3. 验证 v1 MP4 不受影响。
4. 验证拔网、拔相机和杀 live 进程。

### 阶段 4：音频上行

1. 接入真实麦克风。
2. 验证格式、连续性、时间戳和队列。
3. 网络恶化时验证音频优先和有界行为。

### 阶段 5：下行播放和打断

1. 低音量验证持续 PCM 播放。
2. 达成首音 <500 ms。
3. 达成 `stop_audio` <200 ms。
4. 单独验证 AEC 或经平台同意的半双工方案。

### 阶段 6：接入 SaaS 命令

1. 最后才在现有 command dispatcher 增加 start/stop。
2. 使用既有 command ID 去重和 result outbox。
3. 验证命令线程即使 live 完全卡死，正常网络下仍按 0.25 秒取令，且重状态刷新不阻塞命令主进程。

### 阶段 7：静态长稳和巡检并行

1. 静态 30 分钟和 120 分钟换会话。
2. v1 视频上传竞争。
3. 低速、安全场地巡检。
4. 出具性能和验收报告后才转生产默认可用。

---

## 19. 部署和回滚

### 19.1 部署前置

- 平台 staging WSS 可用并提供服务端日志。
- TLS 域名证书有效。
- 身份认证方案已确认；若平台坚持仅 robotId，必须把风险记入交付单。
- Z1 Pro/音频探测报告已完成。
- 并行开发已收口，现有测试全部通过。
- 已有完整备份和已验证回滚包。

### 19.2 低风险部署顺序

1. 部署新模块、依赖和新 systemd service，但不改命令分发。
2. 启用 live service，确认它默认处于 `OFF`、不打开媒体。
3. 运行全部 v1 健康检查。
4. 用本地受控 desired state 进行静态 staging 验收。
5. 再部署 `start_live`/`stop_live` 命令接入。
6. 平台用单个测试设备开启，不立即对所有设备广播。

### 19.3 回滚

回滚必须可在不影响 v1 的前提下完成：

1. 平台停止下发 `start_live`。
2. 将 desired 设为 off，停止并 disable `go2-live-media.service`。
3. 回退 command dispatcher 中两个 action 的局部变更。
4. 保留日志和状态证据，但清除临时媒体缓冲。
5. 重验 v1 心跳、MP4 上传、命令回执和巡检启停。

新服务不应替换任何 v1 文件，因此回滚不需要动地图、路线、视频、outbox 或巡检运行数据。

---

## 20. 明日 Z1 Pro 接入的最小检查单

> 这一节是探测顺序，不是开发授权。全程不需要启动雷达、FAST-LIO 或运动链。

1. 记录 Z1 Pro 电源、网线、Orin 网卡名、MAC、IPv4 和路由。
2. ping `192.168.144.108`，探测 TCP 554。
3. 发 RTSP OPTIONS/DESCRIBE，保存 SDP，重点看音频 track。
4. 用现有 `z1pro_capture.sh probe`。
5. 录 20 秒 MP4，用 `ffprobe` 记录 codec/profile/resolution/fps/duration/audio track。
6. 同时打开第二 RTSP 读者，持续 30 分钟。
7. 导出 1 fps、480P、quality 70 JPEG 样本，统计 P50/P95/max 大小。
8. 同时运行现有 v1 录制，确认不缺帧/断流。
9. 查 ALSA/Pulse/PipeWire/SDK 音频设备，只读记录。
10. 确认 NTP 同步状态和实际时差。
11. 测外网 DNS/HTTPS/WSS 可达性，确认 Z1 Pro 网卡没有抢默认路由。
12. 拔掉 Z1 Pro 后确认 v1 SaaS 服务仍正常。

产出物：

- 网络/路由快照。
- RTSP SDP 和 ffprobe 结果。
- 单/双客户端稳定性结果。
- JPEG 尺寸分布。
- 麦克风/扬声器候选列表。
- 默认路由、NTP 和外网可达性结论。

---

## 21. 开发前必须得到的平台答案

1. `start_live` 的 5 秒验收是否同意拆成“平台创建→狗收到”和“狗收到→`hello_ok`”两段上报？
2. WSS 能否使用设备 token？如不能，仅 robotId 的冒充风险由谁接受？
3. `hello_ok` 能否带服务器时间、sessionId 和最终配置？
4. 音频中断后是否支持 `audio_discontinuity`/会话语音边界重置？
5. 会话中相机或麦克风失效时，平台期望什么文本错误帧？
6. `config.frameRate/jpegQuality` 的允许范围和默认最大值是什么？
7. 下行 PCM 单帧最大大小和建议分块时长是什么？
8. 重复 robotId 同时建立两条 WSS 时，平台保留新连接、旧连接还是都允许？
9. 平台主动关闭的 close code/reason 是什么？120 分钟换会话是否有预告？
10. `start_live` 命令回执是否认可“desired state 已接受”与“流已建立”分开？
11. 平台如何在整机重启后恢复未结束 live 意图：重发 start，还是要求狗持久化？
12. 若真机无可用 AEC，平台接受什么半双工/打断协议？

---

## 22. 开发启动门禁

以下全部成立后，才从“方案”进入“开发”：

- [ ] 并行 AI 开发已收口，工作树差异已审阅。
- [ ] 现有 v1/运动安全测试基线通过。
- [ ] Z1 Pro 单/双 RTSP 和 JPEG 抽帧实测完成。
- [ ] 麦克风和扬声器接口已确认。
- [ ] 平台 WSS staging 可达。
- [ ] TLS/认证决策已确认。
- [ ] 协议未决问题已有书面答复或明确风险接受。
- [ ] 已准备 Python 3.8/aarch64 离线依赖包和校验和。
- [ ] 真狗备份、分阶段部署和回滚路径已准备。

满足这些条件后，实施应先从协议纯函数和假服务器开始，而不是先把 WebSocket 和相机调用塞入现役 SaaS command loop。
