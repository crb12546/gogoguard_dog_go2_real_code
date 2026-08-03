# Go2 Interaction Gateway

这是第六模块的独立交互控制面，负责 Z1Pro 相机/云台和机器狗语音。它不发送机器狗运动指令，不运行 SLAM，也不修改地图。

## 为什么单独建服务

- 工作台和 SaaS 只调用版本化 API，不拼接 shell 命令。
- 云台卡住、相机断流或语音失败不影响定位、导航和最终安全门。
- 真机驱动只接收经过范围校验的参数，不接收任意命令字符串。
- 本机和 CI 默认使用模拟驱动，只有显式 `--hardware` 才会调用设备。

## API v1

| 路径 | 说明 |
|---|---|
| `GET /api/v1/health` | 进程健康 |
| `GET /api/v1/status` | 云台、语音能力、状态和审计 |
| `POST /api/v1/camera/command` | 云台、变倍、拍照、录像切换、框选跟踪、画面点选转向、OSD、翻转、时区、目标识别和快照 |
| `POST /api/v1/voice/say` | 文本播报 |
| `POST /api/v1/voice/stop` | 立即停止播放 |
| `POST /api/v1/voice/volume` | 设置 0–100 音量 |
| `POST /api/v1/voice/pcm?streamId=...` | 16 kHz / mono / S16LE 实时 PCM |

相机命令示例：

```json
{
  "action": "angle",
  "params": { "roll": 0, "pitch": -10, "yaw": 20 }
}
```

点动命令最长 2 秒，结束后必定发送零速率。`rear` 依然由现有 Z1Pro 预置位脚本的大角度门禁保护。

能力表按 Z1Pro 机型过滤：变倍上限为 6x；聚焦、夜视开关、画中画、补光、测温和测距属于通用 GCU 协议但 Z1Pro 硬件不支持，因此只在 `unsupportedActions` 说明，不生成可点击操作。

## 启动

无硬件模拟：

```bash
PYTHONPATH=services/go2_interaction_gateway \
python3 -m go2_interaction_gateway --port 8780
```

机器狗候选运行：

```bash
PYTHONPATH=services/go2_interaction_gateway \
python3 -m go2_interaction_gateway \
  --hardware \
  --network-interface eth0 \
  --host 127.0.0.1 \
  --port 8780
```

非回环地址开启硬件模式时强制使用私有 Bearer token 文件。建议生产环境始终由 Site Console Gateway 在本机代理，不把此端口直接暴露给现场网络。

## 真机依赖与状态

- Z1Pro 使用已验证的 GCU TCP 2332 协议和现有脚本。
- 语音使用与运动运行时同一份锁定 Unitree SDK2 编译的 `go2_voice_control`，服务名为 `voice`；不在部署时临时拉取 Python SDK。
- 真机 ROS 图已确认存在 `/api/voice/request`、`/api/voice/response`、`/audioreceiver`和 `/audiosender`。
- 官方语音客户端的 TTS、音量、PCM 和停止接口已接入候选驱动，但在 Go2 扬声器上还需要真机验收，不得先标记为生产通过。
- 实时麦克风上行、持久播放进程与 SaaS WSS 会话属于下一个纵切面；当前 PCM API 已固定格式和上限，但不得在真机延迟验收前标记为达到 500 ms 播放目标。
