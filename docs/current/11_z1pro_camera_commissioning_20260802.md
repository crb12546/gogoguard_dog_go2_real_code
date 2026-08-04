# Z-1Pro 相机真机切换回执

日期：2026-08-02
机器狗：`LLYJ0001`
结论：Z-1Pro 已成为巡检录像、抓图和相机预置位的正式默认后端；Unitree 内置相机只保留为显式回退。

## 真机接口

- Z-1Pro 通过机器狗 `eth0` 接入，不是 `/dev/video*` USB 摄像头。
- 狗端地址为 `192.168.144.100/24`，相机为 `192.168.144.108`，相机 MAC 为 `0e:f8:a5:44:f5:ef`。
- RTSP `554/tcp` 和 GCU `2332/tcp` 均可达；RTSP `OPTIONS` 返回 200，GCU 只读状态查询成功。
- 同机出现的 Qualcomm `1e0e:9011` 是 `usb0` 网络设备，不是 Z-1Pro 视频接口，不能把它误配成 V4L2 相机。

## 已落地变更

1. `config/camera.env` 将 `GO2_CAMERA_SOURCE` 改为 `z1pro`。
2. 相机录制、上传和预置位脚本在配置丢失时也以 Z-1Pro 为默认；内置相机仍可用 `GO2_CAMERA_SOURCE=unitree_builtin` 显式回退。
3. 统一相机层会把输出目录和时钟门禁参数继续传给 Z-1Pro 子脚本，隔离测试不会再误写正式巡检目录。
4. Z-1Pro 录像从 GStreamer 管线真正进入 `PLAYING` 后开始计时，不再把 1～2 秒 RTSP 建连时间算进片段长度。

## 验收结果

- 请求 5 秒，生成媒体时长 `5.233333333s`；修正前同一请求仅约 `3.6s`。
- 视频为 H.264 High Profile、`1920×1080`、`30fps`，大小 `1,378,975` 字节。
- 抓图为 `1920×1080` JPEG，人工检查画面正常，无黑帧、花屏或明显方向错误。
- `go2-saas-video.service` 为 `active/running`，`NRestarts=0`；没有巡检任务时仍保持空闲，不占用相机持续录制。
- 验收期间机器狗运动进程数为 0，未发送机器狗或云台运动命令。
- 本地完整回归：373 项通过，19 项因环境条件跳过，0 失败。

Z-1Pro 正式装机后又执行了一轮硬件重连复验：RTSP 再次返回 200，GCU 状态查询有应答，
生成 `1920×1080` 快照和 `3.133333333s` H.264 High Profile MP4；Orin 仍以
`192.168.144.100/24` 直连相机，默认联网路由没有被相机网段抢走。正式机上的相机配置和
5 个运行脚本与本地候选 SHA-256 完全一致，相机后端合同测试 3/3 通过，机器狗未运动。
本轮证据保存在：

`/Users/mac/Desktop/20260801 真机 Go2 备份/validation/20260802_z1pro_switch`

原始视频、抓图和机器可读回执保存在：

`/Users/mac/Desktop/20260801 真机 Go2 备份/validation/20260802_z1pro_camera_commissioning`

22:26 再次装机后的现场复验也已通过：正式配置仍为 `GO2_CAMERA_SOURCE=z1pro`；
RTSP `OPTIONS` 返回 200；新抓图为 `1920×1080` JPEG；统一相机入口新录制的
MP4 为 H.264 High Profile、时长 `5.2s`、大小 `1,362,750` 字节。相机网段继续走
`eth0 / 192.168.144.100/24`，默认互联网路由继续走 `usb0`，SaaS command、outbox、
video 三个服务均为 active。复验期间巡检视频门保持关闭，未启动巡检，未发送机器狗或
云台运动命令。本轮实拍证据保存在：

`/Users/mac/Desktop/20260801 真机 Go2 备份/validation/20260802_z1pro_reinstall_validation_2226`

## 回滚

- 相机配置备份：`/home/unitree/go2_fastlio_ws/config/camera.env.before_z1pro_20260802_1822`
- 三个统一相机脚本备份后缀：`.before_z1pro_commission_20260802_1825`
- Z-1Pro 旧计时脚本：`/home/unitree/go2_fastlio_ws/scripts/z1pro_capture.sh.before_stream_clock_20260802_1828`

回滚只应在 Z-1Pro 硬件故障或现场明确决定使用内置相机时执行；正常切换只需配置 `GO2_CAMERA_SOURCE`，不应复制另一套巡检/上传逻辑。
