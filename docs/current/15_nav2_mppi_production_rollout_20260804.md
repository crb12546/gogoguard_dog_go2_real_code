# Nav2 / MPPI 生产投放与证据手册

> 2026-08-04。本文固定“按生产形态开发、用真实运行发现问题”的决策，但运动权必须逐门放开。代码、配置、release绑定和日志格式在各阶段保持不变，不临时拼一套“测试专用链”。

## 当前真实程度

- Nav2 `FollowPath + MPPI Omni -> velocity_smoother -> Collision Monitor -> final safety -> UDP -> Unitree SDK` 的产品链和失效关闭门已实现。
- 候选链曾在Ubuntu 22.04 / ROS 2 Humble ARM64隔离容器完整启动，定位进入TRACKING、授权为假且最终指令全为零。这不是真实地图精度或运动验收。
- 生产日志、日志健康状态、性能采样、SDK `StopMove` 结果和离线诊断已进入当前源码，仍需在Orin从空构建并生成机器回执。
- 固定外参已冻结为 `go2.mount_calibration.v3`，绑定机器人 `LLYJ0001`、MID-360 `ARMCP1U0038561`。第一份符合正式采集v2合同的走场包、正式地图和可激活release仍未产生。
- 2026-08-04从开发机访问 `192.168.123.18` 无响应，所以本次不宣称已部署，也不宣称已验收。

## 上下游合同

| 边界 | 必须得到的输入/输出 | 错误行为 |
|---|---|---|
| 地图与标定 -> 定位 | 唯一active release、manifest SHA-256、PCD/初始化信息、固定外参哈希、机器人和雷达身份 | 任一缺失或不符即拒绝整代运行，不热换单个节点 |
| 定位 -> Nav2 | `map -> odom -> base_link`、持续定位状态、质量档ID、可用性、同一mapVersion/manifest | 身份不符、心跳超时或质量连续不合格即撤销授权 |
| 固定路线 -> Nav2 | release内不可变路线、route SHA-256、切向yaw、合理速度 | 不接受SaaS临时下发一条无审核路线 |
| Nav2 -> 最终安全 | 四级速度、`base_link` 有效点云、定位状态、runtime授权 | 任一关键流超时在0.25 s验收窗内归零；持续定位质量失败在1.0 s内归零 |
| 最终安全 -> Unitree SDK | 有限的 `vx/vy/wz`、单一UDP来源、序号/时间、SDK网卡 | 启动、无效包、UDP看门狗和关停均执行 `StopMove`；非零返回码阻断运动验收 |
| SaaS -> 巡检运行时 | `attemptId`、site/map预期值、幂等指令与快速回执 | 不重启雷达/定位；状态不就绪即拒绝，不自动站立或改姿态 |

## 必须留下的证据

`/data/go2/runtime_logs` 是当前运行代的黑匣目录，权限为0700：

- `runtime-*.jsonl`：运行绑定、定位、授权、安全原因、四级速度、里程计、点云元数据和Go2物理状态。
- `performance.jsonl*`：进程和系统CPU、内存、温度、监视器唤醒迟到。
- `sdk-events.jsonl*`：`Move`失败，以及启动/无效包/看门狗/关停的 `StopMove` 返回码和发生时刻。
- `ros/`：ROS 2节点原始日志，用来补充堆栈和中间件错误。
- `/data/go2/acceptance/*.json` 及 `.sha256`：静态验收与后续运动验收回执。

黑匣只记录点云的帧、尺寸、frame和时间，不把原始点字节再复制一遍；原始环境数据由分场景rosbag封存。单文件有上限、有限保留并预留512 MiB磁盘空间，不允许日志打满系统盘。

黑匣同时以10 Hz发布可写心跳。开始巡检前必须已经成功落盘且绑定当前map/manifest；巡检中连续0.50秒没有心跳、无法写入、连续2秒没有实际落盘，或绑定变化，runtime manager立即撤销运动授权。这样“丢了证据但继续跑”不是可能的正常状态。

现场或回收日志后运行：

```bash
source /home/unitree/go2_fastlio_ws/scripts/env_common.sh
ros2 run go2_nav2_runtime runtime_diagnostics \
  --log-dir /data/go2/runtime_logs \
  --output /data/go2/acceptance/runtime-diagnostic-<new-id>.json
```

输出会指出速度在哪一级消失、最终安全原因、SDK运动/停车失败、CPU/温度风险，并给出每个输入日志的SHA-256。输出文件拒绝覆盖，`healthy` 表示这个日志窗未发现已编码异常，不等于运动指标已验收。

## 投放阶段

1. **ARM64干净产物**：在锁定Ubuntu 22.04 / Humble / aarch64上从空构建，完成 `colcon test`、共享库、配置哈希和安装器检查。
2. **安装但不放运动权**：使用 `deploy/robot_humble/install_runtime.sh --env <absolute-env> --enable`；只在批准的现场窗口、机器人已物理固定或处于安全区时使用 `--start`。
3. **正式release与静态零运动**：只通过 `tools/rollout_runtime_release.py` 进行原子安装/激活/回滚；在真LiDAR和Go2状态下生成 `go2.static_runtime_commissioning.v1`。这一阶段授权必须始终为假、最终速度始终为零，轨迹/性能/SDK日志都必须可写且流动。
4. **物理固定下的断流门**：架空或使用额定牵引系统，有现场急停人员和视频，分别验证指令、点云、定位心跳、定位质量、runtime授权、active map绑定和UDP断流。故障注入必须由封存工具执行，不靠人工随机 `kill` 代替证据。
5. **开阔安全场低速跟线**：先直线和转弯，再全路线；使用外部测绘/动捕检查点和视频，验收SaaS起步小于3 s、横向P95不大于15 cm、最大不大于35 cm。
6. **分场景绕障**：先不可绕强停，再左通、右通、两侧通、两侧堵和行人横穿；每个场景都要外部障碍真值、视频、黑匣和资源采样。验收0.75 s内形成开放侧动作、净空至少35 cm、最终重回固定路线。

## 硬性禁止项

任一项成立都不得进入下一级运动：

- 现役Orin不可达，或机器人/雷达/网卡身份不符合部署环境；
- 没有可重算哈希的正式地图、路线、runtime profile和active release；
- 静态回执未通过，或日志不可写、停更、磁盘余量不足；
- 定位没有TRACKING/可用，运行绑定不一致，Go2物理状态不新鲜或未停稳；
- SDK启动 `StopMove` 返回非零，或任一已执行的看门狗/SDK断流用例不合格；
- 现场没有实体急停、专职急停人员、物理隔离区、视频和必需的外部真值；
- 需要通过放宽定位、点云、授权或停车时限才能继续。

每一阶段失败时，先封存当次release身份、黑匣、rosbag/视频和回执，再根据四级速度边界和 `stopReason` 修改。修改后从当前阶段重做，不跨越一道失败门继续向真机运动放权。
