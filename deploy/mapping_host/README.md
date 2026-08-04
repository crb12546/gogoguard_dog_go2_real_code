# Mapping host services

这四个 systemd system service 运行在 Ubuntu 建图电脑，不安装到 Go2 背板：

- `go2-site-console.service` 提供现场人员界面、不可变地图字节流和提交发布任务；
- `go2-mapping-acquisition-worker.service` 负责遥控狗端持久化 rosbag、可续传拉取与验哈希、GLIM 制图和生成审阅用的三维/二维素材；
- `go2-release-worker.service` 自动生成定位候选、消费封存的回放轨迹并发布 release 版本。
- `go2-rollout-worker.service` 只消费现场人员明确确认的下发请求，经 SSH 主机密钥、狗端哈希复核和自动静态零运动验收后激活版本。

标准路径是 `/opt/go2/gogoguard_dog_go2_real_code` 和 `/data/go2`。部署时先创建无登录权限的 `go2mapping` 用户，并让它拥有 `/data/go2`；Open3D 0.19.0、PyYAML 6.0.2、GLIM、Potree 和 PotreeConverter 按各自锁定版本安装。GLIM 不再依赖人工“大概装一个”：`dependencies/glim.lock.json` 同时锁定 GTSAM、Iridescence、gtsam_points、GLIM 和 glim_ros2 的提交、编译 profile、运行文件及流水线依赖的源码接口。封印安装时会从实际锁定源码验证图、轨迹、子图、配置 dump、bag 自动退出/保存和 offline viewer 导出接口，缺少任一接口都不会生成可供服务复用的回执。服务使用 `ProtectSystem=strict`，只有 `/data/go2` 可写。

审查、制图和发布电脑当前限定为 Ubuntu 22.04 x86_64。原因不是 GLIM，而是当前生产路径使用的 Open3D 0.19.0 没有纳入 aarch64 wheel 合同。`dependencies/mapping_python_cp310_x86_64.txt` 锁定全部 Python 发行包版本和目标 wheel 哈希；四个服务每次启动都会复核环境回执、Python 3.10、架构、安装清单和一个真实 Open3D 点云运算。代码或依赖有任何漂移都会拒绝启动。

二维总览和 Potree 输入转换使用隔离的显式 Conda 工具环境，不把地理库混进机器人 ROS Python。`geospatial-environment.yml` 只记录三项人类可读的求解输入，不是部署文件；生产安装只接受 `geospatial-linux-64.explicit.txt` 中 199 个带 SHA-256 的精确包：

```bash
sudo xargs -a deploy/mapping_host/apt-packages.txt apt-get install -y
sudo apt-get install -y libtbb-dev
sudo tools/install_mapping_python.sh /opt/go2/mapping-python
sudo tools/install_geospatial_environment.sh /opt/go2/geospatial
sudo tools/install_glim_workspace.sh \
  --workspace /opt/go2/glim_ws \
  --dependency-prefix /opt/go2/glim_deps \
  --config-root /opt/go2/glim/config \
  --profile cpu
sudo tools/install_site_console_node.sh /opt/go2/site-console-node
sudo tools/install_site_console_frontend.sh /opt/go2/site-console-frontend
tools/install_potree_converter.sh /opt/go2/potree-converter
sudo apps/go2_site_console/tools/install_potree_runtime.sh /opt/go2/potree-runtime
tools/build_mapping_analysis.sh /opt/go2/mapping_analysis
```

五层依赖安装完以后，不再手工拼用户、目录、令牌和 systemd。先把
`mapping-worker.env.example` 复制成一份现场配置并填写专用网卡地址；配置文件只接受简单
`KEY=value` 数据，统一验真器不会用 root shell `source` 它。随后执行：

```bash
sudo deploy/mapping_host/install_services.sh \
  --env /absolute/prepared-mapping-worker.env \
  --install-only
```

默认动作只创建 `go2mapping` 服务账户、数据目录、权限收紧的配置/随机上传令牌并安装四个 unit，
不会 enable 或 start。把 `/var/lib/go2mapping/.ssh/known_hosts` 中的狗端主机密钥与现场记录独立
核对，并放入 mode 0400/0600 的默认 SSH 私钥后，才可使用 `--enable`；显式 `--start` 才启动
Console、采集和 release 三项服务。rollout 永远不随这三项自动启用，只有真实安装标定和机器人/
雷达身份均已配置后，才能增加 `--include-rollout`。服务安装器和四个启动脚本都会调用
`tools/verify_mapping_host_configuration.py`，核对 Ubuntu/x86_64、配置权限、实际绑定网卡、令牌、
锁定工具路径、SSH 私钥与固定 known_hosts；不能等到现场点击“开始采集”才暴露这些错误。
安装器还会从 `GO2_SITE_CONSOLE_BIND` 原子生成 `/etc/go2/cyclonedds-mapping.xml`：只声明这一
个 `presence_required` 地址，使用 `DontRoute=true`，并把 `AllowMulticast` 设为 `spdp`（只用
组播发现，点云等用户数据走单播）。这是 CycloneDDS 官方推荐的多网卡精确地址选择方式：
[Network interfaces](https://cyclonedds.io/docs/cyclonedds/latest/config/network_interfaces.html)、
[Multicasting](https://cyclonedds.io/docs/cyclonedds/latest/config/multicasting.html)。Humble ARM64
隔离镜像已经用实际 bridge 地址创建/销毁一个空 `rclpy` 节点，配置由
`rmw_cyclonedds_cpp` 成功解析；这只验证配置兼容性，不冒充 x86 建图主机验收。

`cpu` 是可携带的默认配置。只有建图电脑的 NVIDIA GPU、CUDA 工具链和目标架构已做过独立验收时，才将安装命令和 `/etc/go2/mapping-worker.env` 的 `GO2_GLIM_PROFILE` 同时改为 `gpu`。安装脚本不覆盖无回执或回执不匹配的目录；它只复用锁定哈希、profile、二进制哈希和配置文件全部一致的安装。

启动 acquisition worker 前会再执行一次验真：`glim_ros` 必须解析到锁定 workspace，`glim_rosbag`、`offline_viewer` 和 `map_editor` 必须存在且动态库无 `not found`，基础配置和安装回执中的源码兼容证明不得被改写。安装完毕不等于已经验收建图效果；正式电脑仍需用封存 bag 完成一次端到端 GLIM 回放后才能标记为可交付。

Site Console 前端也不从开发机的被忽略 `dist/` 目录直接上线。工具链锁定 Node.js 22.23.2 和 pnpm 11.9.0，分别核对 x86_64/aarch64 官方归档哈希；安装件封存全部前端源文件和产物哈希。`go2-site-console.service` 启动前复核这份回执，代码或静态文件改过却没有重建时直接拒绝服务。Potree 构建也复用同一份锁定 Node 工具链。

生产制图命令显式传入 `/opt/go2/geospatial/bin/pdal`、`/opt/go2/geospatial/bin/gdal_translate` 和 `/opt/go2/potree-converter/bin/PotreeConverter`，不依赖服务用户的 `PATH`。GLIM 的 PLY 是规范源点云；PDAL 以 1 mm 显式尺度生成仅供 PotreeConverter 使用的 LAS 中间件，同时从同一 PLY 生成带地图坐标的密度 GeoTIFF/PNG。地理环境启动门禁核对 199 份 conda package record 的 URL、SHA-256 和内容哈希，并实测 PLY reader、LAS/GDAL writer、GTiff 和 PNG 能力。PotreeConverter 安装器封存 vendor lock、许可证和最终二进制哈希，采集 worker 启动时还会检查动态库解析；源码提交锁定但二进制被换掉的安装不能再参与制图。

`mapping-worker.env.example` 还绑定狗的 SSH 地址、现场网卡地址和机器人上传令牌文件。Site Console 拒绝监听 `0.0.0.0`/`::`；生产启动必须提供仅服务账户可读的 32 字符以上随机令牌，狗端保存同一令牌的只读副本。只有带正确 Bearer 令牌的机器人客户端才能写入健康和扫描数据，错误请求在读取业务载荷前返回 401。现场人员先点“连接机器狗并检查”，acquisition worker 才通过固定主机密钥让狗从日常运行切入互斥的 PointCloud2 建图模式。预检不只查四类 ROS 话题的名字和类型；LiDAR、IMU、pass marker 和里程计都必须各实际收到两个新消息，且狗端日常定位/导航运行时已停止，页面才允许“开始采集”。服务账户必须设置 `HOME=/var/lib/go2mapping`、预置只读 SSH 私钥和固定 `known_hosts`，不得使用密码自动化或关闭主机校验。

真机第一次上电时，先在建图主机执行静态验收。不带 `--execute` 只打印计划，不连狗；显式执行也只切换数据模式，不发姿态、速度或巡检指令：

```bash
python3 tools/commission_mapping_source.py \
  --robot-host 192.168.123.18 --operator '现场交付员'

python3 tools/commission_mapping_source.py \
  --robot-host 192.168.123.18 --operator '现场交付员' \
  --evidence-dir /data/go2/acceptance --execute
```

第二条命令无论中途成功或失败都会执行恢复步骤，并以独占文件名写出 JSON 和 SHA-256，随后把两个文件设为只读。

启动脚本会加载 ROS 2 Humble 和锁定的 GLIM overlay；用户点“开始采集”后 worker 才让狗端 systemd 启动 rosbag。准备门禁连续读取两组点云、IMU 和里程计消息，不但检查活性，还检查 `lidar_link`、小端 26 字节 PointXYZRTLT 布局、`lidar_imu`、`odom -> base_link` 和 Livox 原始加速度 `g` 单位；任一不符都会恢复日常模式，不允许开始录包。暂停和进入采集复核不停录，只有覆盖检查全部通过并确认“开始制图”才会封包。

狗端录包位于 `/data/go2/mapping-captures/<session>/bag`，网络中断不停录。停止后狗端先完成 rosbag2 SQLite 收尾、话题断帧统计和逐文件 SHA-256；建图主机用 rsync 可续传拉到 `/data/go2/mapping-intake/<session>/bag`，验证 `remote_seal.json` 后才进 GLIM。本地自动诊断包为 `/data/go2/mapping-intake/<session>/diagnostic_bundle.tar.gz`。停止、拉取、封存和恢复日常模式均为持久化状态；断网或 worker 重启后继续，不重开一个会话，也不把半包交给 GLIM。

跨遍对照不再调用旧的 Python 等距步进删点脚本。`go2_mapping_analysis` 用 ROS 2 的 rosbag2 C++ reader 读取封存数据，按 GLIM 优化后的 `map -> lidar_link` 轨迹变换每帧，再用 OctoMap `computeDiscreteUpdate` 的体素射线遍历生成“命中/确实可见”证据。只有另一遍对该体素确实可见时，“没看到”才能成为临时物体候选的反证。构建脚本先在同一文件系统的临时 workspace 完整编译，再原子放入目标路径；回执封存三份源码和可执行文件哈希。采集服务启动时还会执行 `ldd`，源码漂移、二进制被换或缺动态库都会被挡住。

底层安装器等价执行的目录/令牌原则如下；正常交付不要再手工执行这一段：

```bash
sudo install -d -o go2mapping -g go2mapping /data/go2/{site-console,mapping-intake,captures,mapping-jobs,maps,release,validation-inputs}
sudo install -d /etc/go2
sudo sh -c 'umask 077; openssl rand -hex 32 > /etc/go2/site-console-ingest.token'
sudo chown go2mapping:go2mapping /etc/go2/site-console-ingest.token
sudo install -m 0644 deploy/mapping_host/*.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now go2-site-console.service go2-mapping-acquisition-worker.service go2-release-worker.service
```

release worker 只自动推进到 `published`。现场人员必须在页面确认机器狗已停在安全区域，
随后 rollout worker 才会下发；它不自动重试中断任务。狗端先核对机器人 ID、雷达序列号、
版本和全部文件哈希，再原子更新 active 指针，并自动生成 `go2.static_runtime_commissioning.v1`
只读回执。两轮数据流、狗体停稳或最终零指令任一失败，狗端回滚且 Console 不显示激活。
建图端同时核对安装回执和静态回执后才把任务标记为 `active`。服务账户必须预置 SSH 私钥和固定 `known_hosts`，不得保存密码或关闭主机校验。
完成这两项并在 `/etc/go2/mapping-worker.env` 设置 `GO2_ROBOT_HOST` 后，再单独执行：

```bash
sudo systemctl enable --now go2-rollout-worker.service
```

建图和审阅不允许假装知道雷达斜装角度；release 必须有真实验证过的
`base_link -> lidar_link` 安装标定。把 `mapping-worker.env.example` 中的
`GO2_MOUNT_CALIBRATION`、`GO2_ROBOT_ID` 和 `GO2_LIDAR_SENSOR_ID` 配好后，Site
Console 会把坐标契约、安装标定和厂家内部标定组合成不可变
`go2.release_calibration_bundle.v1`。这个完整标定包会随 release 地图封存；任一
机器人、雷达、坐标契约或内部标定不一致都会在录制前阻止正式采集。每个正式封存清单都绑定这四类身份，GLIM 会在运行前复核，地图版本库会在发布前再复核。对“新场地先走出参考路线”的流程，安装外参用于把 GLIM 的 LiDAR 轨迹恢复为狗身路线。历史/工程冒烟包仍可调试 GLIM 并生成本地工程素材，但无法进入地图版本库。
