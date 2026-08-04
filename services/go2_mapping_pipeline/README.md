# Go2 Mapping Pipeline

这是运行在建图电脑/主机上的离线制图服务，不是狗上的实时巡检节点，也不是浏览器前端。

当前实现的生产边界：

1. 验证 rosbag 同时包含 `/mapping/livox/lidar` `sensor_msgs/msg/PointCloud2` 和 `/mapping/livox/imu` `sensor_msgs/msg/Imu`；
2. 对原始 bag 大文件和 GLIM 配置计算 SHA-256，保存每条命令和状态；
3. 每次采集使用独立 `dump_path`，不共用 `/tmp/dump`；
4. 强制区分 `base_link -> lidar_link` 斜装外参和 MID360 内部 `T_lidar_imu`；
5. 校验 GLIM 图、子图、TUM 轨迹和跳变；
6. 多次采集产生 GLIM offline viewer 合并工单，只有工程审查后的新 dump 才能继续；
7. 用 GLIM 官方 offline viewer 导出规范 PLY；PDAL 以明确的 1 mm LAS 尺度桥接到锁定版 PotreeConverter，禁止把不受 2.1.1 支持的 PLY 直接传给它；
8. 用 PDAL `writers.gdal` 从同一 PLY 生成带地图坐标的点数 GeoTIFF，再用 GDAL 生成现场总览 PNG；
9. 用同一条 GLIM 轨迹导出每帧 `map` 坐标点云和雷达位姿，交给锁定的 DUFOMap 1.1.1 区分静态、动态和证据不足几何；
10. OctoMap 光线遍历只记录每次 acquisition pass 是“有占用/完整看清且为空/遮挡未知”，不再用自定持久度阈值决定地图去留；
11. 封装为 `MapVersionStore` 不可变审阅版本，证据、任务、主 Potree 点云、逐次对照点云和二维总览属于同一版；
12. 将历史 bag 自动分为建图输入、定位回归、控制回归和外部精度证据，禁止用内部里程计自证精度；
13. 把审阅审计、路线、定位地图、运行配置、标定包和验证证据冻结为精简的不可变真机 release；大型 GLIM/Potree/总览素材保留在其父审阅版本，不重复复制到 Orin；
14. 现场人员明确确认狗已停稳后才排队下发，狗端完整验哈希和机器人/雷达身份，整代运行时以新地图重启并返回可核验回执后才标记激活。

每次 PLY 导出后先运行几何质量硬门禁，默认检查点数、非有限点比例、水平尺寸、占用网格、单格密度和地面倾角。输出
`artifacts/quality/result.json`/`metrics.json`/`report.html`，以及顶视高度、顶视密度、正视、侧视、等距和 GLIM 轨迹叠加 PNG。门禁失败会保留全部诊断产物和 `logs/events.jsonl`，但状态停在 `map_quality_failed`，不得进入审阅版本库。跨遍的去程/回程/复访对照图在后续稳定性提取阶段由 pass marker 生成，不从单张合并点云猜测。

二维现场总览已是必需生产产物：地图原点、分辨率、像素尺寸、范围、仿射变换、PNG 尺寸、源点云哈希和三个文件哈希必须一致，否则审阅版本拒绝发布。总览只供现场人员确认禁入区和路线，不反过来参与 GLIM 配准，也不能用空白画布替代。

## 关键输入限制

GLIM 仅接受 `PointCloud2`。现有 FAST-LIO 的 `/livox/lidar` 是 `livox_ros_driver2/CustomMsg`，不可直接拿现有 bag 假装成 GLIM 输入。为了让两种格式永远不会被误认，建图模式将 Livox `xfer_format=0` 的 PointXYZRTLT `PointCloud2` 发布到独立话题 `/mapping/livox/lidar`，IMU 发布到 `/mapping/livox/imu`。这个格式为每个点保留 `float64 timestamp`；不使用丢失每点时间的普通 XYZI。采集适配器还会在每帧原始雷达到达时发布 `/mapping/acquisition_pass` `std_msgs/msg/String`，自动标记去程、回程和复访。流水线会在运行 GLIM 之前同时检查这三个话题和消息类型；缺少 pass marker 的历史 bag 可用于 GLIM 研究，但不能伪装成可自动生成跨遍稳定性证据的新采集。

进入建图模式不再只看“话题存在”。建图电脑会连续读取两组真实消息，强制确认点云是
`lidar_link` 且采用小端 26 字节 PointXYZRTLT 布局、IMU 是 `lidar_imu`、里程计是
`odom -> base_link`，并确认静止时 IMU 加速度模长在 `0.50～1.50 g`。Livox Driver2
的原始加速度单位是 `g`，GLIM 再以
`acc_scale=9.80665` 转成 `m/s²`；如果某次换驱动后消息已经是约 `9.8 m/s²`，系统会在
rosbag 启动前失败并恢复日常模式，不能生成一张看似成功但尺度和重力都错误的地图。两组样本
的点云布局、frame、单位、模长和换算系数会写入 `go2.mapping_source_semantics.v1` 回执。

`T_lidar_imu` 不使用没有来源的默认值。生产记录为 `config/mid360_internal_calibration.json`：Livox 2024-04-22 官方手册说明 IMU 三轴方向与点云坐标相同，并给出 IMU 芯片在点云坐标中的位置 `x=11.0 mm, y=23.29 mm, z=-44.12 mm`。因此 GLIM 的 IMU -> LiDAR TUM 变换记录为 `[0.011, 0.02329, -0.04412, 0, 0, 0, 1]`。流水线仍要求带 `calibration_id`、来源和 `validated=true`，不允许用斜装的 `base_link -> lidar_link` 外参替代它。

依据：[Livox Mid-360 User Manual](https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf) “Coordinates”（手册页 12）和“IMU Data”（手册页 15）。

## 工程合并不交给现场用户

GLIM 当前的多会话合并依赖 offline viewer 的全局配准、精配准、因子创建和重叠子图优化。它保留在工程工作台，不会伪装成现场人员能回答的三选一问题。现场人员只会看到“还需要补走”或“正在制图”，不会看到因子图参数。

## 工程命令入口

现场界面后续通过 API 调用同一个服务；命令行只用于部署、排错和可重复验收：

```bash
PYTHONPATH=services/go2_mapping_pipeline:src/go2_site_ops \
python3 -m go2_mapping_pipeline validate-calibration

PYTHONPATH=services/go2_mapping_pipeline:src/go2_site_ops \
python3 -m go2_mapping_pipeline prepare-session \
  --root /data/go2/mapping-jobs \
  --glim-config /opt/go2/glim/config \
  --session-id capture-001 \
  --site-id 园区-A \
  --operator 现场交付员 \
  --bag /data/go2/captures/capture-001

PYTHONPATH=services/go2_mapping_pipeline:src/go2_site_ops \
python3 -m go2_mapping_pipeline catalog-datasets \
  --dataset-root /data/go2/replay-library \
  --output /data/go2/catalogs/replay-library.json

# 对任意已有 PLY 独立生成可视质量包，也可选叠加 GLIM TUM 轨迹
PYTHONPATH=services/go2_mapping_pipeline:src/go2_site_ops \
python3 -m go2_mapping_pipeline inspect-map-quality \
  --source-ply /data/go2/replay/map.ply \
  --trajectory /data/go2/replay/traj_lidar.txt \
  --output /data/go2/replay/map-quality

# 历史 CustomMsg 只读转换：输出必须是一个尚未存在的新目录
PYTHONPATH=services/go2_mapping_pipeline:src/go2_site_ops \
python3 -m go2_mapping_pipeline convert-legacy-livox \
  --source /data/go2/legacy/bag_002 \
  --output /data/go2/replay-library/bag_002-glim
```

安装外参也不允许手填一个“约 34°”后直接发布。狗端
`tools/run_humble_mount_calibration_capture.sh` 只启动 Livox、传感器自身 LIO 和被动记录器，
没有运动发布能力；它要求现场人员显式确认后，用手持遥控器低速完成一组动作，结束时无条件恢复
SaaS。建图电脑对每组封存 JSONL 给出“合格/补采”和中文动作提示，至少三组合格且彼此一致才产生
`measured` 解算：

```bash
PYTHONPATH=services/go2_mapping_pipeline:src/go2_site_ops \
python3 -m go2_mapping_pipeline inspect-mount-calibration-capture \
  --capture /data/go2/mount-calibration/run-01.jsonl

PYTHONPATH=services/go2_mapping_pipeline:src/go2_site_ops \
python3 -m go2_mapping_pipeline inspect-mount-calibration-campaign \
  --capture /data/go2/mount-calibration/run-01.jsonl \
  --capture /data/go2/mount-calibration/run-02.jsonl \
  --capture /data/go2/mount-calibration/run-03.jsonl

PYTHONPATH=services/go2_mapping_pipeline:src/go2_site_ops \
python3 -m go2_mapping_pipeline solve-mount-calibration \
  --capture /data/go2/mount-calibration/run-01.jsonl \
  --capture /data/go2/mount-calibration/run-02.jsonl \
  --capture /data/go2/mount-calibration/run-03.jsonl \
  --output /data/go2/mount-calibration/measured.json
```

`measured.json` 仍然不能授权地图或运动。另三组未参与拟合的验证数据必须导出应用候选外参后的
`base_link` 点云和用独立验证轨迹注册的共同坐标点云。锁定版 Open3D 从计划中指定的地面区域做
稳健平面拟合，并对至少两个固定结构区域做 point-to-plane ICP；人不填写“通过”或残差数字：

```bash
PYTHONPATH=services/go2_mapping_pipeline:src/go2_site_ops \
python3 -m go2_mapping_pipeline extract-mount-calibration-evidence \
  --plan /data/go2/mount-calibration/validation-plan.json \
  --output /data/go2/mount-calibration/independent-observations.json

PYTHONPATH=services/go2_mapping_pipeline:src/go2_site_ops \
python3 -m go2_mapping_pipeline promote-mount-calibration \
  --solution /data/go2/mount-calibration/measured.json \
  --evidence /data/go2/mount-calibration/independent-observations.json \
  --calibration-id go2-001-mid360-001-20260802 \
  --validated-by 现场交付员 \
  --output /data/go2/calibration/go2-001-mid360-001.json
```

发布器会重新计算地面 P95、固定结构平移/旋转 P95，拒绝复用拟合数据，绑定精确 solution、原始
采集、独立点云、设备 ID 和坐标契约哈希，再用运行时 `MountCalibration` 合同自检并封存 0444
文件及 SHA-256。完整现场动作和验证计划见
`docs/current/10_mount_calibration_commissioning_20260802.md`。

`convert-legacy-livox` 使用锁定的 `rosbags==0.11.3`，将旧 `/livox/lidar` `CustomMsg` 无损重包为 26 字节 PointXYZRTLT `PointCloud2`，并把 bag 记录时间统一改为传感器事件时间。它会在新 bag 内写入源数据全量 SHA-256、时间延迟统计、输出哈希和逐点校验结果。转换不会向历史数据伪造 `/mapping/acquisition_pass`，因此只能用于 GLIM 研究和建图流水线回归，不能用于多遍稳定性审查、直接定位回归或生产地图发布。

生产环境不由浏览器直接启动 SSH、ROS 或 GLIM。`run-acquisition-worker` 在建图电脑上读取 Site Console 的持久化会话；先经固定 SSH 主机密钥调用狗端唯一的 `control_mapping_mode.sh enter`，确认日常定位/导航运行时已停止、专用 PointCloud2/IMU/pass/Odometry 话题类型精确，并且每个话题都实际观测到两个新消息。录制随后由狗端 `go2-mapping-recorder@<session>.service` 在 NVMe 上执行，不依赖 SSH 会话存活；暂停只改界面状态，不切断 bag。建图电脑对狗端状态的连接失败只记录为网络事件，不会误判录制已停。

收尾按 `remote_stop_pending -> transfer_pending -> sealing -> mapping_mode_exit_pending` 的持久化状态推进。狗端先停止 rosbag，从 SQLite 消息表计算逐话题计数、频率、最大间隔和 P95 间隔，再给全部文件做 SHA-256 并生成 `remote_seal.json`。建图电脑用带 `--partial` 和 checksum 的 rsync 可续传拉取，只有逐文件哈希和文件集全部一致后才封存 `go2.mapping_capture_manifest.v2` 并运行 GLIM。任一步断网或 worker 重启都从当前状态继续；若狗端录制失败，也会优先拉回它能够封存的 JSON/JSONL/日志证据。

每个会话在 `/data/go2/mapping-intake/<session>/` 自动产生 `diagnostic_bundle_manifest.json` 和 `diagnostic_bundle.tar.gz`，汇总狗端的 rosbag 日志、主机/话题快照、2 秒系统指标、逐话题断帧统计、传输事件、采集 worker 状态、GLIM 和地图工厂日志。封存成功后才调用 `control_mapping_mode.sh exit` 恢复日常 FAST-LIO 和 active-map runtime；恢复失败保留在无运动输出的建图模式并持久化退避重试。预检 15 分钟没有进入录制也会自动恢复。部署入口是 `deploy/mapping_host/go2-mapping-acquisition-worker.service`；服务账户与 rollout worker 共用只读 SSH home 和固定 `known_hosts`，不保存密码、不关闭主机校验。

新场地第一遍现场走出的参考线会作为 `go2.reference_route_trace.v1` 封入 capture manifest，其每个点都有与原始点云同时域的时间戳。GLIM 完成后，流水线在同一时刻插值 `traj_lidar.txt` 的优化位姿，并通过已验证的 `T_base_lidar` 恢复狗身中心，生成 `map` 坐标的 `go2.map_reference_route.v1`。该制品绑定 capture manifest、原路线 trace、GLIM 轨迹和安装标定四份 SHA-256；时间对不上、标定未验证或任一输入被替换都会停止出图。

正式现场采集封存为 `go2.mapping_capture_manifest.v2`，且只接受
`captureClass=production_field_mapping`。清单同时绑定完整覆盖、非空
acquisition pass、bag 文件集、机器人/雷达身份、坐标契约、
`T_base_lidar` 和 MID-360 内部标定。GLIM 在运行前校验清单与 bag，
地图工厂在发布 review 版本前再校验并将清单原文封入地图版本。
不带正式清单的 bag 自动归类为 `engineering_unsealed`：它可用于本地
GLIM 调试，但不能进入地图版本库。

后续状态通过 `run-session`、`create-build`、`accept-merged-dump`、`produce-review-artifacts`、`generate-review-tasks`和 `publish-review-version` 显式推进。`extract-stability-observations` 先生成注册帧和可观测性证据，再运行 DUFOMap；`generate-review-tasks` 只接受带有精确版本、参数、许可证和合同哈希的 `go2.dynamic_map_observations.v2`。旧 `go2.stability_observations.v1` 只作诊断，无法生成可发布审阅版。只有“其他采集对该连通区确实完整可观测”时，未击中才能成为给现场人的缺席证据。

## 从审阅版到真机版

`prepare-release` 冻结审阅审计和路线；`build-localization-map` 只接受与 GLIM + DUFOMap 合同绑定的静态体素和人工复核区域，用固定版 Open3D 0.19.0 生成定位 PCD；`run-validation` 独立计算定位、路线和安全指标，不能接收调用方传入的 `passed=true`；`publish-release` 只封存全部证据通过的精简真机版本。从旧阈值产物伪造算法名称、替换参数或替换审阅任务，都会因哈希不匹配而停止。

生产环境由 `run-release-worker` 自动推进这些状态。验证工具先把带逐 bag 哈希的 `go2.validation_suite_plan.v2`、bag 和三份 trace 放进同一个只读数据集目录，再用 `submit-validation-run` 排队；worker 会在实际执行前重新计算每个 bag、候选地图、路线、运行配置和三份 trace 的哈希，并确认 trace manifest 绑定的是同一份计划。四道门的 JSON 会由 release worker 从封存 trace 再算一遍并逐字段比较，不能通过手写 `passed=true` 绕过。中途异常的任务不会猜测重试，而是要求新建 run id。release worker 最多推进到 `published`，永远不自动下发。

Site Console 的“下发到当前机器狗”会写入持久化请求，由独立 `run-rollout-worker` 经固定 SSH 主机密钥和 rsync 传输到狗端 `.incoming`。狗端安装器在独立 staging 中验证所有文件、manifest、机器人 ID 和雷达 ID 后原子安装并切换 active pointer；定位/导航/安全运行时必须以新的实例 ID、状态序号、精确地图哈希和禁止运动状态返回回执。随后安装器自动完成同一运行实例的静态零运动验收，封存两轮话题、狗体停稳、授权为假和最终三轴零指令证据。`activate-release` 同时核对安装回执与静态回执的完整哈希，缺一不可；失败时狗端回滚上一版，rollout 中断也不会自动重试。对应服务文件在 `deploy/mapping_host/`。

精度证据只能来自 `surveyed` 或 `motion_capture` 外部参考。旧 FAST-LIO 的 `/Odometry` 和 `/cloud_registered` 可以做回归比较，但不能证明它自己的绝对位置和朝向准确。长路线必须沿全程提供测量检查点，默认相邻检查点不超过 30 米；600 米路线至少需要 21 个参考样本。

历史数据目录只读取 `metadata.yaml`，所以生成得很快；真正进入验证任务时，`replay_dataset_identity` 才会对 bag 内每个文件做 SHA-256 并封存，保证报告和回放数据一一对应。
