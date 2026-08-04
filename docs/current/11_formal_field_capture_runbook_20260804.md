# 2026-08-05 正式现场采集手册

这次直接按正式链路跑。原始 rosbag 以狗端 NVMe 为唯一权威；建图电脑只负责控制、可续传拉取、验哈希、GLIM 和地图工厂。断开 SSH、Wi-Fi 或网线不会让狗端停录。

## 到场前一次性做完

1. 把当前代码和 systemd unit 部署到狗端和建图电脑，不混用昨天的 worker 或录包脚本。
2. 狗端 `/etc/go2/go2_runtime.env` 保留 `GO2_MAPPING_CAPTURE_ROOT=/data/go2/mapping-captures`，并且该盘至少留 5 GiB 可用空间。
3. 建图电脑 `/etc/go2/mapping-worker.env` 设置：
   - `GO2_ROBOT_RECORDER_COMMAND=/home/unitree/go2_fastlio_ws/scripts/control_mapping_recording.sh`
   - `GO2_ROBOT_CAPTURE_ROOT=/data/go2/mapping-captures`
   - 正确的狗端 IP、SSH 用户、固定 `known_hosts`、机器人 ID 和雷达 ID。
4. 外参只使用 `go2-u2-mid360-v3`：平移 `[0.235, 0, 0.125] m`，pitch `32.242667°`，roll/yaw `0°`。
5. 确认狗端日常运行和建图模式没有同时活动，然后由 Site Console 完成“连接机器狗并检查”。不人工启动第二个 rosbag。

## 现场怎么跑

1. 在 Site Console 点“开始采集”。界面进入录制后，狗端 systemd 已经接管 rosbag。
2. 按现场路线正常走；四足运动导致的高度晃动保留在原始过程数据里，不当作固定外参变化。地面微小高差也如实记录。
3. 断网时不要另开 session，也不要手动停狗端服务；同一 session 会继续在狗端录制，建图电脑持续记录连接失败并在恢复后继续。
4. 覆盖和 pass 证据齐全后，按界面的正常收尾操作进入制图。不要直接执行 `control_mapping_mode.sh exit`，它也会在录制未停时拒绝退出。

## 收尾时系统自动做什么

```text
狗端停止 rosbag
  -> SQLite 逐话题统计
  -> 狗端逐文件 SHA-256 封存
  -> rsync 可续传拉取
  -> 建图电脑逐文件重新验哈希
  -> 生成正式 capture manifest
  -> 恢复狗端日常模式
  -> GLIM
  -> 地图工厂和诊断包
```

这些步骤分别持久化。断网或 acquisition worker 重启只会从当前步骤继续，不会把未验证的半包交给 GLIM。

## 每次都会留下的证据

狗端 `/data/go2/mapping-captures/<session>/` 中包含：

- SQLite rosbag 分段和 `metadata.yaml`；
- `rosbag.log`、`events.jsonl`、`system_metrics.jsonl`；
- 开始/结束两组主机状态和 ROS 话题快照；
- 每 2 秒的磁盘空间、bag 字节数、负载和网卡收发/丢包；
- 每个话题的消息数、实际频率、最大断帧、P95 间隔和超限次数；
- `capture_integrity.json`、`remote_seal.json` 和全部文件 SHA-256。

建图电脑 `/data/go2/mapping-intake/<session>/` 中包含：

- 已验证的狗端 bag 和诊断；
- acquisition worker 所有状态转换、SSH/rsync 失败、重试次数和传输回执；
- GLIM 命令、配置、轨迹、退出码和完整日志；
- 地图质量、动态处理、构建和审阅阶段的结构化日志；
- `diagnostic_bundle_manifest.json` 和 `diagnostic_bundle.tar.gz`。

## 现场结束后看什么

Site Console 中会话能继续进入 GLIM，就说明狗端封存、拉取和逐文件验哈希已通过。若会话失败，不要删狗端 session；先保留建图电脑的 `diagnostic_bundle.tar.gz`。即使录制在 bag 创建前失败，worker 也会尝试拉回狗端已生成的 JSON、JSONL 和日志。

工程人员需要快速确认时，只读地查看：

```bash
sudo systemctl status go2-mapping-acquisition-worker.service --no-pager
sudo find /data/go2/mapping-intake/<session> -maxdepth 2 -type f -printf '%p %s bytes\n' | sort
sudo tar -tzf /data/go2/mapping-intake/<session>/diagnostic_bundle.tar.gz
```

不必为“看日志”对原始包做任何修改或重建。
