# 建图主机依赖与启动合同（2026-08-02）

## 结论

建图电脑不是“装上几个库就行”。它同时运行 GLIM、Open3D、rosbags、PDAL/GDAL、PotreeConverter、地图稳定性 C++ 分析器和现场审查台。以前这些组件有的只锁顶层版本，有的假定开发机已经留下 `dist/` 或编译产物，因此一次能跑不代表下一台电脑还能跑。

现场采集主机目标明确限定为 **Ubuntu 22.04 x86_64 / ROS 2 Humble**。独立阿里云离线 worker
限定为 **Ubuntu 24.04 x86_64 / ROS 2 Jazzy**，使用另一组 CPython 3.12、GLIM Jazzy 和 Noble
地理工具锁。GLIM 本身仍支持 arm64，但完整审查/发布路径没有可交付的 aarch64 分析环境，所以
不把“GLIM 能编译”误写成“整台现场建图主机支持 arm64”。

## 五层独立安装

1. `tools/install_mapping_python.sh` 安装 CPython 3.10 环境。`mapping_python_cp310_x86_64.txt` 锁定 84 个发行包的版本和目标 wheel SHA-256；启动探针导入 NumPy、OpenCV、Open3D、rosbags、PyYAML，并执行一次真实 Open3D 点云降采样。
2. `tools/install_glim_workspace.sh` 按完整 commit 构建 GTSAM、Iridescence、gtsam_points、GLIM 和 glim_ros2；CPU 是默认 profile，禁止 `-march=native`。
3. `tools/install_geospatial_environment.sh` 使用 micromamba 2.8.1 和单平台显式锁安装 199 个包。每一行都是完整 URL 加 SHA-256，不在现场重新求解。Conda 官方说明显式文件用于同平台精确复现，[micromamba 也原生支持显式 spec](https://mamba.readthedocs.io/en/stable/user_guide/micromamba.html#explicit-spec-files)。
4. `tools/install_potree_converter.sh` 从锁定 commit 构建 PotreeConverter 2.1.1；回执绑定最终二进制、vendor lock 和许可证哈希。`tools/build_mapping_analysis.sh` 在同一文件系统的临时 workspace 编译 OctoMap 跨遍分析器，成功后才放入目标路径并封存源码/二进制哈希。
5. Site Console 前端使用锁定 Node.js 22.23.2 和 pnpm 11.9.0 从干净源树构建；服务不读取仓库里被忽略的旧 `dist/`。Potree 1.8.2 运行时另有逐文件离线 manifest。

五层彼此独立，某一层重建不会悄悄覆盖另一层。目标目录已有内容但没有匹配回执时，所有安装器都拒绝覆盖。

## 服务启动门禁

采集 worker 开始接收任务前依次验证：

- Python 环境根路径、全部 distribution 版本和 Open3D 运算；
- 本地地图分析器源码/二进制和动态库；
- PotreeConverter 二进制和动态库；
- 199 份 conda package record 的 URL、SHA-256、记录内容，以及 PDAL 的 `readers.ply`、`writers.las`、`writers.gdal` 和 GDAL 的 GTiff/PNG 能力；
- GLIM profile、上游 commit、配置、可执行文件、ROS package prefix 和动态库。

路径环境变量不能把命令偷换到另一份同名程序：PDAL、GDAL 和 Python 都必须 `realpath` 到已封存环境。release、rollout 和 Site Console 同样先验证锁定 Python；审查台再额外核对前端源码/产物回执和 Potree 运行时 manifest。

服务集成也不再是 README 中的一串人工命令。`install_services.sh` 默认只安装不启动，统一创建
服务账户、数据目录、私密环境文件、随机上传令牌和四个 unit；rollout 需要单独显式启用。
`verify_mapping_host_configuration.py` 把环境文件作为数据解析而不是 shell 执行，并在每项服务启动前
核对目标平台、字段完整性、锁定路径关系、实际网卡地址、令牌权限、默认 SSH 私钥及固定
`known_hosts`。建图模式切换和 release 下发的 SSH/rsync 都显式忽略用户 SSH 配置、禁用密码，
强制批处理和主机密钥校验，不能因某台交付电脑的 `~/.ssh/config` 更宽松而降低发布门禁。
同一门禁要求 `CYCLONEDDS_URI=file:///etc/go2/cyclonedds-mapping.xml`；安装器从现场绑定 IPv4
生成只包含一个 `presence_required` interface、`DontRoute=true` 和 `AllowMulticast=spdp` 的
配置。2026-08-02 已在狗上 Humble ARM64 隔离镜像用动态 bridge 地址完成一次空 `rclpy` 节点
创建/销毁，实际 RMW 为 `rmw_cyclonedds_cpp`，证明 XML 能被 Humble 运行库解析且没有进入狗端
DDS 网络；这项证据不替代最终 x86 主机的网卡发现与真实 bag 验收。

## 已完成与未完成

在 macOS arm64 开发机上已完成：

- 84/84 个目标 wheel 在 `pip --require-hashes` 下下载通过，共 656,531,442 字节；
- 199/199 个 Linux-64/noarch Conda 包由显式锁下载通过，共 243,618,604 个压缩字节；
- 两组归档均独立重算 SHA-256，与锁完全一致；
- 全部安装/漂移/启动合同单元测试通过。

精确机器证据在 `docs/current/evidence/mapping_host_dependency_download_validation_20260802.json`。
这台 Mac 不能执行 Linux x86_64 二进制，因此下列项目仍是**现场采集主机**部署门，而不是
已完成项。云端离线 worker 已另行在 Ubuntu 24.04/Jazzy 实机验收，不改变这些现场联机门：

1. 在最终 Ubuntu 22.04 x86_64 电脑运行全部安装器；
2. 启动四个 systemd 服务并通过所有运行探针；
3. 用一份封存真 bag 完成 rosbag → GLIM → PLY → LAS/Potree → GeoTIFF/PNG → 审阅任务的完整回放；
4. 记录资源、时延和产物哈希后才把该电脑标记为可交付。
