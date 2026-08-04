# Go2 背板 Humble 构建基线

目标是备用 NVMe 上的 JetPack 6.2.2 / Ubuntu 22.04 / ROS 2 Humble。现役盘不执行原地升级。

当前真机只有一块现役 NVMe，因此先允许一个严格隔离的兼容性试验，不把它当生产验收：
`Dockerfile.trial` 在当前 JetPack 5 内核上运行官方 Jammy/Humble aarch64 用户态，
`tools/run_humble_container_trial.sh` 只做 ROS 图发现。容器根文件系统只读、删除全部 Linux
capability、启用 `no-new-privileges`，不挂设备、宿主目录或 Docker socket；探针源码也没有
publisher、subscription、client 或 service。它只能回答 Humble/CycloneDDS 是否能穿过
`--network host` 发现 Go2 状态话题，不能证明目标工作区能编译，更不能授权运动。

图发现通过后，`Dockerfile.build-trial` 与 `tools/run_humble_container_build_trial.sh` 才执行
目标源码构建。这个容器只使用 Docker bridge 下载依赖，不共享宿主 network namespace，
也不挂狗体设备或 Docker socket；构建命令不会启动任何 ROS 节点。源码和构建状态只挂到
显式的试验目录。它会按锁定提交安装 Unitree SDK2、Unitree 消息、
Livox SDK2、small_gicp，并调用与原生 Jammy 相同的 `tools/build_humble_workspace.sh` 和
`colcon test`。失败产物留在试验目录诊断，但不安装任何服务，不可能被 SaaS 启动。

2026-08-02 已在本项目真机 Orin 上完成这一隔离构建：13 个目标包全部编译成功，持久
`colcon test-result` 为 52 项、0 错误、0 失败、0 跳过。Livox Driver2 参与完整编译，仅排除
其发布版上游源码自带的格式测试，没有排除项目自有测试。完整日志、xUnit/CTest、镜像与依赖
摘要位于桌面备份 `validation/20260802_humble_full_build_trial/`。该结果只关闭构建兼容性风险，
不授权安装、启动传感器或运动。

`tools/run_humble_live_source_trial.sh` 是构建后的下一道只读真机门。它会拒绝已有传感器、定位或
运动进程，临时停止 SaaS，在只读、无 capability 的 host-network 容器里只启动 Livox 驱动和
观察探针，然后无条件清理容器并恢复 SaaS。`mapping` 模式验证专用 PointCloud2 字段、物理帧和
每一个点的事件时间；可选的 30 秒档只用于时钟漂移审计。例如：

```bash
sudo tools/run_humble_live_source_trial.sh \
  go2/humble-build-trial:20260802 /absolute/repository /absolute/trial-state \
  mapping-clock-audit.json mapping 30
```

2026-08-02 真机最终短测和 30 秒长测均通过 PointCloud2/逐点时间合同，且试验结束后 SaaS
恢复 active、相关容器和进程为 0。长测发现 LiDAR/IMU 对主机共同漂移约 10 ms/30 s；所以这道
门只证明 LIO 所需的同源雷达/IMU数据可用，不证明机身、相机或建图电脑已经统一时钟，也不允许
绕过 `T_base_lidar` 标定门启动完整 FAST-LIO。

依赖必须来自三份锁文件，不允许 `colcon build` 临时拉取最新代码：

- `unitree_sdk2.lock.json`：真机备份中已验证的官方 aarch64 SDK 版本；
- `unitree_ros2.lock.json`：只引入官方 `unitree_go` 消息，仓库自己的 `unitree_api` 保持唯一控制消息定义；
- `small_gicp.lock.json`：连续定位使用的固定 VGICP/GICP 版本。

安装顺序（示例路径可改，但必须使用绝对路径）：

```bash
sudo xargs -a deploy/robot_humble/apt-packages.txt apt-get install -y
tools/prepare_unitree_ros2_interfaces.sh /opt/go2/src/unitree_ros2
tools/install_unitree_sdk2.sh /opt/go2/deps
tools/install_livox_sdk2.sh /opt/go2/deps
tools/install_small_gicp.sh /opt/go2/deps
tools/build_humble_workspace.sh /opt/go2/src/unitree_ros2 /opt/go2/deps
```

构建脚本会拒绝错误的 ROS 版本、Unitree 提交、缺失的动态库或 small_gicp 配置。它只把官方 `unitree_go` 加进工作区，避免与本仓库的 `unitree_api` 重名。
它还会拒绝非 Linux aarch64 或非 Ubuntu 22.04 的目标，避免在 x86 建图电脑或旧 20.04 系统上误产出一套看似成功、实际不能上狗的二进制。

`env_common.sh` 在运行时优先使用 `GO2_ROS_DISTRO`，默认先找 Humble、再兼容旧盘 Foxy。生产环境文件必须设置 `GO2_ROS_DISTRO=humble`、安装标定文件、机器人 ID 和雷达序列号。
还必须设置建图电脑在狗端可达的 `GO2_SITE_CONSOLE_URL`，以及指向模式为 0400/0600 的
`GO2_SITE_CONSOLE_TOKEN_FILE`；该文件保存与建图电脑相同的随机上传令牌，令牌本身不写进
环境文件。安装器会安装但明确禁用
`go2-mapping-capture.service`；它不随开机启动，只能由建图电脑在现场人员请求准备采集后启动。
该服务与日常 FAST-LIO 和 active-map runtime 互斥，并且不包含任何速度/姿态输出节点。

正式采集由 `go2-mapping-recorder@<session>.service` 在狗端 NVMe 执行，默认根目录为 `/data/go2/mapping-captures`。它依赖建图数据源服务，却不依赖发起它的 SSH 会话；网线、Wi-Fi 或建图电脑中断时仍持续录制。环境文件必须保留以下存储合同：

```bash
GO2_MAPPING_CAPTURE_ROOT=/data/go2/mapping-captures
GO2_MAPPING_MINIMUM_FREE_BYTES=5368709120
GO2_MAPPING_MAX_BAGFILE_BYTES=4294967296
GO2_MAPPING_METRIC_PERIOD_S=2
```

每个 session 同时保留 bag、`rosbag.log`、`events.jsonl`、`system_metrics.jsonl`、起止主机/话题快照、`capture_integrity.json` 和 `remote_seal.json`。停止后由建图电脑验哈希拉取；在建图电脑确认传输完成前，不要人工删除该 session。`control_mapping_mode.sh exit` 会拒绝在录包还活着时停掉建图数据源。

构建和测试全部通过后，用受控安装器部署用户级服务。默认只安装，不启动：

```bash
deploy/robot_humble/install_runtime.sh --env /absolute/go2_runtime.env --enable
```

只有在现场调试窗口、机器人已架空或位于安全区域时才增加 `--start`。安装器会拒绝非
Humble、错误工作区、缺少真机二进制、缺少硬件身份或错误地图根目录；不会替现场人员
猜网卡、雷达角度或地图版本。正式地图由建图电脑运行
`tools/rollout_runtime_release.py`，经 SSH/rsync 传到临时收件目录，狗端完整验哈希后才
原子安装并切换 active 指针。建图服务只有拿到狗端的精确回执才会显示“已激活”。

安装器不只查一个启动脚本：它会确认 Livox、FAST-LIO、坐标转换、持续定位、Nav2 MPPI、碰撞监视、最终安全节点、UDP 发送器和 Unitree SDK 接收器全部存在，并用 `ldd` 拒绝缺少共享库的产物。
它还会同时更新系统级 SaaS 指令、视频和 outbox 服务，避免 Humble 工作区已经升级、系统却仍运行旧的 5 秒指令轮询。默认安装模式只写入 unit；`--enable` 只设为开机启动；只有明确使用 `--start` 时才重启服务并启用 0.25 秒缓存轮询和常驻 ROS 服务客户端。

正式下发流程会在新运行代仍保持禁止运动时，自动做一次不发任何消息、不调任何服务的静态运行时验收：

```bash
source /home/unitree/go2_fastlio_ws/scripts/env_common.sh
ros2 run go2_validation_runtime static_runtime_commissioning \
  --operator '现场验收员'
```

上面的命令只保留为工程人员重新检查的入口，现场交付人员不需要打开终端。狗端安装器会自动调用同一工具，并把结果绑定到新运行实例；只有静态回执通过，建图主机才把 release 标为 active。失败时新指针沿用现有事务回滚到上一版，Site Console 显示本次下发失败且不会自动重试。

工具从本机不可变 active release 自动取地图版本和 manifest 哈希，不让人手抄。它必须观测到两轮运行时、定位、安全、点云、里程计和 Unitree 物理状态，并确认授权为假、最终 `/cmd_vel` 三轴全零后，才在 `/data/go2/acceptance` 写只读 JSON 和 SHA-256。这只证明静态运行链安全可用；回执中始终明记 `localizationAccuracyVerified=false`，不能代替后续外部真值精度验收。

地图切换会重启整套定位/导航软件，但不会执行 `StandUp()` 或 `BalanceStand()`：Humble
常驻运行时启动 SDK 接收器时不传 `prepare-posture`。只有旧的人工受控按需巡检启动链会
显式传入这个参数。这样发布地图只能令速度链归零，不能借软件重启改变狗的物理姿态。

正式 active 运行时还订阅 Unitree 官方 `/lf/sportmodestate`。`startPatrol` 不发送站立命令，
只允许状态新鲜、状态码属于真机已验证的 `{0, 1001}`、没有姿态动作进行中、已经停稳，并处于
默认站立、平衡站立或正常运动模式的狗开始。`1001` 是 Unitree Sport API 的 DAMP 标识，
本项目这台健康静止的 Go2 会在消息的 `error_code` 字段持续报告该值；不能把所有非零值都当作
硬件故障。除这两个白名单值外的未解释状态仍然一律失败关闭。定位或机器人状态在巡检中中断时，
运行管理器撤销运动授权，最终安全节点在授权超时后继续归零。候选地图离线回放明确豁免真机状态
订阅，且硬件输出始终关闭。
