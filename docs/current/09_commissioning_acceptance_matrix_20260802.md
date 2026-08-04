# 上电、上图与运动验收矩阵

> 2026-08-02。本文只记录“什么证据能证明什么”。未生成指定证据时，代码已实现不等于真机已验收。
>
> **2026-08-04 口径更新：**系统所有者已将当前单轴安装冻结为
> `go2.mount_calibration.v3 operator_fixed_geometry`。下文 v2“3 组拟合 + 3 组独立验证”保留为
> 旧求解路线的历史验收设计，不再是这台固定安装的开放门禁；当前门禁改为正式采集 v2 封存包、
> 固定外参身份/哈希核验以及候选运行时静态与安全场地验收。

## 当前结论

- 本地离线链路：最新候选顶层 454 项测试在项目锁定的
  rosbags 0.11.3、NumPy 2.2.6、OpenCV 4.13.0.92、Open3D 0.19.0 和 PyYAML 6.0.2
  隔离环境中全部执行并通过，
  0 失败、0 跳过；其中此前被系统 Python 跳过的安装外参求解、独立点云几何复核、Nav2 参数
  突变和多帧定位累计均已真实运行。证据为
  `docs/current/evidence/offline_full_suite_locked_analysis_20260802.json`。该次运行仍是 macOS arm64，
  不冒充 Ubuntu x86_64 二进制验收。
  Python 全量编译和仓库完整性检查 0 断裂。前端生产构建通过，只有既有的大 chunk 警告。
  Linux x86_64 目标的 84 个 Python wheel 和 199 个 PDAL/GDAL Conda 包已实际下载并逐包重算
  SHA-256，证据为
  `docs/current/evidence/mapping_host_dependency_download_validation_20260802.json`；由于本机是
  macOS arm64，这仍不冒充 Ubuntu 建图电脑上的二进制运行验收。
- Ubuntu 22.04 / ROS 2 Humble / Orin：已在现役 Orin 的隔离 Jammy/Humble arm64 容器完成
  13 个目标包构建，持久测试结果为 52 项、0 错误、0 失败、0 跳过。该结果证明目标用户态和
  源码构建兼容，不等于已在备用 NVMe 原生部署或通过生产运行验收。完整证据封存在桌面备份
  `validation/20260802_humble_full_build_trial/`，机器回执 SHA-256 为
  `903503b9ddc35ec97f2a002d0aa42344ad93177b85f7a789fd3a9a145c2124c5`。随后将现场审查台
  收紧为明确网卡监听和 Bearer 上传鉴权；加固后的同一候选再次完成 13 包、52 测试全绿，
  本地 369 项回归和前端构建也通过。最终候选证据位于
  `validation/20260802_humble_secured_candidate_build_trial/`，回执 SHA-256 为
  `5a5af1a2e199bc9f748f30bf38d167d122ba4bf78b6f537cb9c2871fcc061668`。
  发现增量安装树同时残留旧 `0.0.0` 和新 `0.1.0` 元数据后，没有沿用该安装树；旧树整体移动到
  狗端可恢复归档，再从空 `build/install/log` 完成 4 分 55 秒干净构建。干净安装树仅含
  `0.1.0`，13 包、52 测试及本地 370 项回归全部通过。最终干净构建证据位于
  `validation/20260802_humble_clean_release_build_trial/`，回执 SHA-256 为
  `0e38bf2d1c65987844887ce53c16be6b1bf77c2e384748d2708e7d0e47bf1734`。
- 新 Humble 候选日常整栈已在现役 Orin 的隔离容器做完一次可重现静态启动验收：
  容器使用 `--network none`、无设备、无 capability、只读根文件系统，且显式禁止硬件输出。
  最终一轮用时 3.018 秒进入通过态，定位进入 `TRACKING`，Nav2 controller、
  velocity smoother、collision monitor、路线管理器和最终安全门均在同一 ROS 图上。
  40 个最终指令样本均为三轴零，运行授权始终为假，图中没有
  `/api/sport/request` 发布器和硬件节点，全部进程干净退出。完整失败/修正/成功证据位于
  `validation/20260802_humble_candidate_static_stack/`；最终回执 SHA-256 为
  `efcc215835a2021278f3cfccb0e29f6b61fff6a8b229ae527effc2467e6d216e`。这只证明候选组合、
  Humble 参数语义、运行时绑定和零授权门正确；输入为人工静态点云，回执也明确写入
  `localizationAccuracyVerified=false`，不得冒充真实定位精度、起步时延或运动验收。
- 旧 Ubuntu 20.04 / ROS 2 Foxy 静态基线：2026-08-02 已只读实测。Livox、IMU、旧 FAST-LIO、
  Unitree 状态均有活数据，狗保持静止且图中无 `/cmd_vel`、`/patrol_cmd` 发布者；但目标坐标契约
  明确不通过——旧 `/cloud_registered_body` 仅做 LiDAR→IMU 内参变换便标成 `base_link`，没有应用
  实测安装外参。因此这份证据只能证明旧硬件数据源可用，不能冒充新的 Humble 静态验收。
- 新 Humble 完整日常运行时：尚未生产部署，尚未生成
  `go2.static_runtime_commissioning.v1` 通过回执。与它分开的无运动安装标定链已经在 Humble
  隔离容器完成静态真机验收；加固后最终候选又复测 15.016 秒，记录 300 个机身状态和 141 个
  雷达里程计样本；去掉 2 秒初始化后的位移为 1.474 cm、旋转为 0.242°，所有三个子进程干净退出，SaaS 恢复 active，
  没有运动或生产话题发布。该项只证明被动标定采集源可用，不代表已经测出安装外参。
  最终候选复测证据位于桌面备份
  `validation/20260802_humble_candidate_mount_static/`，回执 SHA-256 为
  `f70a1be36d8941932a10dca2c4d874dfc036340d75fabcc0c978d3516ad1dc40`。
- 2026-08-02 重连后，干净候选首次静态复测暴露了 Livox 驱动仅在退出阶段发生的 `SIGSEGV`：
  数据和零运动门已通过，但进程退出码为 `-11`，因此没有把该次记录冒充成功。ARM64 `gdb`
  栈确认 Livox SDK 自带 spdlog 1.3.1 与 Humble 同进程系统 spdlog 发生 ELF 符号替换和 ABI 混用。
  SDK 现将内部符号绑定到自带实现，并在反初始化时只释放自己的命名 logger。修正后连续三轮
  15 秒启动—采集—关停均退出 0，三个子进程全部 `finished cleanly`，SaaS 每轮恢复 active，
  无运动或生产控制发布。完整失败/成功对照证据位于
  `validation/20260802_livox_shutdown_fix_trial/`，目录清单 SHA-256 为
  `9187ec9c55cff87f30c880afabe2231bacd9a6eaa35512673a004f0165a18e68`。
  最终修正源码随后又从空 `build/install/log` 完成 5 分 17 秒 ARM64 干净构建，13 包和 52 项
  测试全部通过，安装树只含 `0.1.0`。干净产物上的第一轮真雷达静态试验虽正常关停，但
  FAST-LIO 姿态漂移 8.20°，被门禁拒绝并保留；第二轮原门限通过，稳定窗口为 3.13 cm / 0.795°，
  三个子进程仍全部正常退出。完整构建日志及通过/失败双份回执位于
  `validation/20260802_humble_spdlog_clean_release_build_trial/`，机器回执 SHA-256 为
  `ebc7393a42353c90978c12b39ad798083f3d1bff3d38deadf65580e58afd762f`。这证明最终 ABI 修正进入干净产物，
  同时说明启动收敛质量仍必须门禁，不能把“进程活着”当成定位可信。
  该风险现已进入活动地图常驻运行时：狗静止时连续维护 5 秒 FAST-LIO
  位移/姿态收敛窗口，`startPatrol` 仅读内存结果。两份上述真轨迹回放分别稳定拒绝和
  收敛后就绪；ARM64/Humble 增量构建 13 包、52 项 ROS 测试、另 31 项运行时合同测试和
  严格 flake8 全部通过。回放原始 JSONL 与回执封存在
  `validation/20260802_fastlio_warm_health_gate_final/`，`SHA256SUMS` 哈希为
  `47b145b791105a3775cba735e0150a7c034eb06c4de4b99c285d6a413dba7247`。代码仍只在隔离候选，未生产部署。
- Humble 建图原始源：已用受限容器只启动 Livox PointCloud2 输出和只读探针。最终短测 61 帧
  LiDAR、1,186 帧 IMU，字段、物理帧和全部逐点绝对事件时间通过；30 秒长测 282 帧 LiDAR、
  5,962 帧 IMU 仍全部通过。结束后 SaaS 为 active，容器和相关残留进程为 0。证据封存在桌面
  `validation/20260802_humble_mapping_pointcloud2/`。该结果没有启动 FAST-LIO，也没有伪造尚缺的
  `T_base_lidar`，因此只关闭“原始数据格式/逐点时间不可用”这一项风险。
- 最终候选又完成一次 6 秒零运动复测：57 帧 LiDAR、1,187 帧 IMU、120 帧机身状态，字段、
  帧、逐点时间、静止与无命令发布全部通过；回执位于
  `validation/20260802_humble_candidate_mapping_static/`，SHA-256 为
  `099dcb4e8504aae3a937003e27db5fa98a467855502545018c072a109544e26e`。
- 2026-08-03 又在现役狗上封存第一份原生新格式静态 rosbag：31.131 秒、313 帧
  PointCloud2、6,227 帧 IMU，共 6,540 条消息；数据库 SHA-256 为
  `b23262ad50a47e4cc25d0bbbd1c68206e8f78b2ef4b712cfb05b5a9028229c56`。只读安全探针的
  逐点时间、静止和无运动发布检查全部通过，SaaS 恢复 active。文件经 Mac 逐项核对后上传到
  Ubuntu 24.04 / ROS 2 Jazzy 云端，锁定 GLIM 直接完成 281 位姿、1 子图的离线处理，并成功导出
  PLY、Potree 和带地图坐标的总览；12 个审查产物集合哈希为
  `f0e225697d256a3f12ea8bc70cfcb67dd318e6d26ce1c668a5cd404b7981fdee`。机器证据为
  `docs/current/evidence/native_pointcloud2_cloud_mapping_smoke_20260803.json`。该数据没有运动、
  pass marker、参考路线或安装外参，所以只证明“原生真机数据可端到端制图”，不属于生产地图。
- 建图准备门已补上消息语义而不再只查活性：连续两组真实消息必须是 `lidar_link`、小端
  26 字节 PointXYZRTLT、`lidar_imu`、`odom -> base_link`，且 Livox IMU 加速度模长必须在 `0.50～1.50 g`；GLIM
  固定用 `acc_scale=9.80665` 转成 `m/s²`。五轮既有 Humble 真机证据中的 10 个样本为
  `0.982～1.017 g`，落在门内；模拟“驱动已输出 9.80665 m/s²”和错误 frame 均在 rosbag
  启动前被拒绝并触发日常模式恢复。该语义写入 `go2.mapping_source_semantics.v1` 回执，
  相关及全仓回归计入本轮 454 项全绿。
- GLIM 安装封印不再只核对提交号和编译产物：它会同时读取锁定提交中的实际源码，证明
  `graph.bin`、LiDAR/IMU 轨迹、六位子图目录、配置转存、`config_path`、自动退出、dump 保存和
  offline viewer 导出接口仍与流水线合同一致；缺少任一接口会在安装回执生成前失败。该合同已对
  锁定的 GLIM `aafbbff…` 与 glim_ros2 `4dccdaa…` 原始源码通过，并用删除轨迹接口的反例验证
  会拒绝封印。证据为
  `docs/current/evidence/glim_source_compatibility_validation_20260802.json`。它证明“将来源码漂移不会
  静默进入生产”，仍不能替代正式 x86 主机上的实际编译和端到端 bag 回放。
- 真机硬件身份已通过 SaaS 运行环境和 Livox SDK 发现回调核对：机器人 `LLYJ0001`，MID360
  序列号 `ARMCP1U0038561`。后续动态采集、验证和 v2 标定必须精确绑定这两个身份。
- 2026-08-03 已实际执行首轮动态安装标定工作流，但两份已封存运动文件均被拒绝，合格拟合组仍为
  **0/3**。第一份包含趴卧/起身和聊天等待；第二份累计转动约 859°，且封口时仍在运动。两次启动级问题也都在
  武装前被拦住，SaaS 恢复 active。采集器现在只在精确武装后写样本，正式窗口要求全程站立，名义时长结束后
  在狗端自动等待连续停稳 2 秒，累计转动超过 720° 会明确拒绝。机器证据为
  `docs/current/evidence/mount_calibration_field_attempts_20260803.json`，原始文件备份在
  `validation/20260803_mount_calibration_fit/`。这只证明被动工作流和拒绝门真机有效，不代表已测得外参。
- 30 秒审计还观察到 LiDAR 与 IMU 相对主机时钟分别共同漂移约 10.91 ms 和 9.58 ms。安装外参
  采集会同时记录两路设备时间和同一狗端主机的单调接收时间，求解器分别拟合仿射时钟后再以
  角速度相关细化偏移，并对接收残差、漂移、相关性和歧义设拒绝门，因此它不要求先把设备强行
  校成同一绝对时钟。LIO 内部相对同步也未因此判失败；但相机与建图电脑加入融合前，仍需建立
  可审计的跨主机时间基准。
- Humble 容器通信可行性：已在现役 JetPack 5 / kernel 5.10 上用只读、无 capability 的
  Jammy/Humble arm64 容器发现 121 个话题，并精确发现
  `/lf/sportmodestate: unitree_go/msg/SportModeState`。回执哈希为
  `da5d4a85d857442a0c37d3fee1b4094650917889cfbdf59f0f1e41f5565803d4`；该项不包含订阅活性、
  目标工作区构建或运动授权。目标工作区构建已经由下一道独立门给出证据。
- 运动真机：尚未验收，所以不宣称定位精度、起步时延、路线误差或绕障效果已达标。

## 证据矩阵

| 门禁 | 通过标准 | 唯一可接受证据 | 当前 |
|---|---|---|---|
| 旧盘硬件数据基线 | LiDAR、IMU、FAST-LIO、Unitree 状态有活数据，狗静止且无运动发布者 | 只读 probe JSON、rosbag、原始日志及 SHA-256 | **已通过数据活性与静止项；目标坐标契约未通过** |
| Humble 容器 ROS 图发现 | Humble/CycloneDDS 在当前 Orin 内核精确发现 Unitree 状态类型，探针无发布/订阅/服务表面 | 只读容器参数、镜像摘要、probe JSON 与 SHA-256 | **已通过；仅为通信可行性** |
| Humble/Orin 构建 | 仓库全部 ROS 包编译与 `colcon test` 通过 | `tools/build_humble_workspace.sh` 完整日志和产物哈希 | **已从空构建/安装目录通过：13 包；52 测试、0 失败；安装树无旧版本残留；未代表生产部署** |
| Humble 建图 PointCloud2 原始源 | 物理帧、7 字段、26 字节点、逐点事件时间和静止隔离全部真实可用 | 只读 probe JSON、驱动日志、源码/二进制哈希和 SHA-256 | **已通过：61 帧短测 + 282 帧/30 秒长测；未启动 FAST-LIO** |
| Humble 被动安装标定源 | 独立 LiDAR LIO 与机身状态同时记录；静态稳定；无运动发布表面；所有进程干净退出并恢复 SaaS | `go2.mount_calibration_static_trial.v2`、完整 JSONL、launch 日志和 SHA-256 | **最终候选静态真机通过；关停 ABI bug 修正后连续正常退出；最终干净产物一次姿态门失败、原门限重试通过，故启动质量门不可删除；尚未做动态解算** |
| 跨设备共同时间 | LiDAR、IMU、机身、相机和建图电脑使用可审计的同一时间基准 | 长时钟差 trace + 对齐配置/硬件状态 | **外参采集的单主机仿射对齐代码门已实现；跨主机/相机共同时间仍未通过** |
| 建图模式互斥 | mapping 激活时 base/runtime 均不激活 | 狗端 systemd 回执 + 建图主机静态验收 JSON | 未验收 |
| 建图数据活性 | LiDAR、IMU、pass、Odometry 类型精确且各观测两个新消息；PointCloud2 为小端 26 字节 PointXYZRTLT、frame 精确且 IMU 原始单位为 `g` | `tools/commission_mapping_source.py --execute` 只读 JSON + `go2.mapping_source_semantics.v1` + SHA-256 | **原始 LiDAR/IMU 的布局、frame、逐点时间和 10 个真机 IMU 样本已通过；完整 pass、Odometry、语义门和服务互斥尚未在正式 x86 主机联机验收** |
| 日常模式恢复 | 无论预检成败，mapping 退出且 base 重启 | 同一静态验收回执中的 restoration 段 | 未验收 |
| 日常运行时静态安全 | active release 精确，全链数据流动，狗停稳，授权为假，最终三轴指令为零 | 狗端 `go2.static_runtime_commissioning.v1` 只读 JSON + SHA-256，且其完整内容/哈希封入建图主机 `robot_activation.json` | **无硬件输出的 Humble 候选整栈已通过隔离静态启动；生产 active release 与真 LiDAR/里程计的 `go2.static_runtime_commissioning.v1` 仍未验收** |
| 安装标定 | 至少三组动态采集各自可观测且结果一致；另用至少三组不重用的数据验证地面和两个固定结构；设备 ID、坐标契约和全部哈希封入 v2 | 动态采集及中文质量报告、measured solution、独立点云观察、`go2.mount_calibration.v2` 与 SHA-256 | **静态源已通过；真机动态流程已运行但两份数据均被正确拒绝，合格组 0/3；独立几何复核和 v2 发布未验收** |
| 采集封存 | 录制状态、全部话题、覆盖证据和 bag 内容一致 | capture manifest、bag SHA-256、只读封存目录 | **原生 LiDAR/IMU 静态工程 bag 已在真机封存并跨狗/Mac/云端核对；正式 pass、Odometry、参考路线和覆盖证据仍未真机验收** |
| 审查台上传边界 | 生产只监听明确现场网卡；健康/扫描写入口必须用所有者只读令牌；错误令牌不改变会话 | 认证集成测试、启动合同、加固候选 ARM64 构建回执 | **代码及离线/ARM64 构建已通过；尚未在正式建图电脑部署** |
| 建图质量 | 固定结构 P95 误差不大于 10 cm，动态物不进定位图 | 外部测量点 + 跨遍稳定性报告 + 审阅审计 | 未验收 |
| 自动初始定位 | 至少六个独立摆放覆盖 ≥2 m 和 ≥90°；全部在 5 s 内进入可信定位；外部位置 P95 ≤15 cm、yaw P95 ≤2° | `purpose=placement` 的独立 bag + 测绘/动捕真值 | 代码门禁已实现，未真机验收 |
| 持续定位与恢复 | 2–5 Hz 地图匹配，不盲走、不跳变；一次真实 `LOST→TRACKING` ≤15 s，恢复后外部误差 ≤20 cm / 3° | 独立 `purpose=loss_recovery` bag、定位 trace 和外部真值 | v3 回放计划已强制该场景，未真机验收 |
| `startPatrol` | 平台到机与机器端回复分别 <0.5 s，首次最终合法非零速度 <3 s；命令路径不重启雷达/定位 | 同一 `attemptId` 的 SaaS timing、runtime start timing 和最终 `/cmd_vel`，输入哈希封存 | 常驻客户端、开机自恢复、0.25 s 候选轮询、崩溃安全执行账本、FAST-LIO 后台收敛门及判定器已实现；本机 454 项及本轮 Orin 配置/接线 Python 25 项通过；真轨迹回放通过，但生产仍是旧 5 s Foxy 服务，未真机起步时延验收 |
| 路线精度 | 外部横向 P95 ≤15 cm、最大 ≤35 cm；yaw P95 ≤5°；不倒退跳点且参考速度物理合理 | 沿全线测绘/动捕检查点，间隔不大于 5 m，不用自身里程计自证 | 路线切线 yaw 已强制进入 MPPI PathAlign/PathAngle，MPPI 与速度平滑器均禁止倒车；独立 evaluator 已实现，未真机验收 |
| 绕障和失效安全 | 1 m 内障碍已真实检测；左右通道均在 0.75 s 内向开放侧绕行、净空 ≥35 cm、重回路线；加速度和资源预算通过；命令、有效点云、定位进程心跳、运行时授权断流以及 active map 绑定变化均 ≤0.25 s 输出零；点云仍活跃但连续匹配质量失败时 ≤1.0 s 撤销定位可用性，不把 2.5 Hz 配准强改成高算力 10 Hz | 分场景 bag + 外部障碍真值 + safety/runtime trace + 视频 | 最终安全门已改为 0.20 s 上限、10 Hz 定位心跳、0.10 s 地图绑定检查；损坏/截断/全无效点云不再续命；定位质量容错仍为 1.0 s。局部代价层现覆盖含 3 cm 外扩的机身半径再加至少 35 cm，且限制过陡的代价衰减；Mac 454 项、Orin 25 项配置测试、ARM64 Humble 13 包/52 项测试通过。候选整栈的零授权/零指令静态门已真实启动验证，但尚未真机运动验收。 |
| 一键回滚 | 新 release 失败时恢复旧指针和整代运行时，不保留非零命令 | 安装/回滚回执、active manifest 哈希、SDK StopMove 记录 | 未真机验收 |

## 上电顺序

1. 隔离 Humble/Orin 构建门已通过；选定容器或备用 NVMe 作为生产载体时仍不覆盖现役系统。
2. 原始 PointCloud2/IMU 和被动安装标定源静态门已通过；按
   `10_mount_calibration_commissioning_20260802.md` 完成三组动态解算和三组独立几何复核，再在
   候选载体执行完整建图服务与 FAST-LIO 静态验收。
3. 执行候选 release 的无硬件输出回放，再执行架空/牵引下的 UDP 断流刹车。
4. 只在前三步有封存证据后，由现场急停人员在场进行低速定位、路线和绕障验收。

任一运动项没有外部真值或视频，只能记为“运行过”，不能记为“验收通过”。
