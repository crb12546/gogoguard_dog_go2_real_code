# 阿里云离线建图服务器交付要求（2026-08-03）

## 角色边界

这台 ECS 只处理已经在现场封存的 rosbag、GLIM 三维建图、点云审查素材和离线验收，不参与机器狗实时控制，也不直接通过公网订阅 ROS 2/DDS 点云。

现场链路保持为：

```text
机器狗 -> 现场 Mac/采集端（实时状态、三维预览、原始录包）
       -> 原始数据封存并核对 SHA-256
       -> 加密上传阿里云 /data/go2
       -> GLIM / 稳定性分析 / Potree / 离线验收
       -> 审阅通过的不可变发布包
       -> 现场确认后下发机器狗
```

现有 `go2-mapping-acquisition-worker.service` 绑定现场以太网地址、CycloneDDS 和狗端 SSH，不得原样部署到公网 ECS。云端 acquisition/upload worker 会在现场与云端边界拆分完成后单独启用。

## ECS 规格

- 架构：`x86_64/amd64`，不要 ARM 实例；
- 操作系统：阿里云官方 Ubuntu Server 24.04 LTS 64 位镜像，不要 20.04、22.04 或第三方镜像；
- CPU：最低 8 vCPU，推荐 16 vCPU；选择计算型或通用型实例，不要突发性能型；
- 内存：最低 32 GiB，推荐 64 GiB；
- GPU：首台不需要。仓库锁定配置默认使用 GLIM CPU profile；GPU/CUDA profile 必须另做性能和正确性验收后才能启用；
- 系统盘：100 GiB SSD；
- 数据盘：最低 500 GiB，推荐 1 TiB ESSD/高性能 SSD，单独格式化为 ext4 并通过 `/etc/fstab` 挂载到 `/data/go2`；该路径必须是真实挂载点，不能是符号链接；
- Swap：16 GiB，仅作为编译/异常峰值保护，不作为内存替代；
- 地域：选择与现场/办公网络上传路径稳定且接近的中国内地区域；
- 时间：启用 chrony/NTP，时区设置为 `Asia/Shanghai`。

首台采用 CPU 配置的理由：当前仓库 `dependencies/glim.lock.json` 已封印 CPU profile；GLIM 官方将 CUDA 列为可选依赖。先取得可复现基线，再决定是否值得增加 GPU。

## 网络与安全组

- 需要公网 IP 或公司 VPN/堡垒机可达地址；
- 入方向只开放 TCP 22，并限制为公司出口 IP、指定运维 IP或 VPN 网段；禁止 `0.0.0.0/0`；
- 不向公网开放 8765、ROS 2 DDS UDP、数据库或任何随机高端口；
- Site Console 如需访问，通过 SSH 隧道、VPN或后续配置的 HTTPS 反向代理，不直接暴露明文 8765；
- 允许出站 TCP 443/80 和 DNS，用于 Ubuntu/ROS 软件源及仓库锁定依赖下载；若企业网络限制 GitHub、ROS、Node、Conda/PyPI 下载，应提供正式代理或制品缓存；
- SSH 使用密钥认证，关闭 root 远程登录和密码登录；
- 创建一个具备 `sudo` 权限的部署用户，由运维保存和轮换密钥；不要在聊天或仓库中保存密码/私钥；
- 建议启用加密云盘和实例/数据盘快照。原始 rosbag 在云端完成哈希核对前，现场副本不得删除。

## 运维负责的基础准备

1. 创建 ECS、系统盘、数据盘和安全组；
2. 初始化 ext4 数据盘并永久挂载 `/data/go2`；
3. 创建部署用户并配置 SSH 公钥与 sudo；
4. 安装并启用 `openssh-server`、`chrony`；
5. 安装基础包：

   ```text
   ca-certificates curl git rsync build-essential cmake
   python3 python3-venv xz-utils iproute2
   ```

6. 按 ROS 2 官方 Ubuntu deb 流程配置软件源并安装 ROS 2 Jazzy `ros-base`；
7. 确认 ECS 能访问仓库锁定文件中使用的 HTTPS 下载地址；
8. 将以下交付信息通过公司安全渠道提供：公网/内网地址、SSH 用户名、允许访问的来源 IP、数据盘设备与挂载结果。私钥不进入仓库。

基础验收输出：

```bash
uname -m                         # 必须为 x86_64
source /etc/os-release && echo "$ID $VERSION_ID"  # 必须为 ubuntu 24.04
python3 --version                # Ubuntu 24.04 系统 Python 3.12
df -hT /data/go2                # ext4，容量符合要求
timedatectl                      # NTP synchronized: yes
free -h
```

## 项目方负责的锁定安装

基础主机交付后，由项目仓库中的安装器完成并生成逐项哈希回执：

- ROS 2 Jazzy rosbag/CycloneDDS 依赖；云端不安装现场采集 worker；
- GLIM 1.2.2 锁定源码栈：GTSAM 4.3a0、Iridescence、gtsam_points、GLIM、glim_ros2；
- CPython 3.12 下的 Open3D、NumPy、rosbags、PyYAML等哈希锁定环境；
- PDAL/GDAL显式 199 包环境；
- OctoMap稳定性分析器；
- PotreeConverter 2.1.1 和离线 Potree运行时；
- Node.js 22.23.2、pnpm 11.9.0和 Site Console静态产物；
- 云端离线 worker、数据上传封存和任务状态服务。

不要由运维单独执行 `pip install open3d`、安装任意版本 GLIM、跨版本升级系统，或启用 GPU/CUDA profile。项目安装器会核对平台、版本、源码提交、二进制哈希和运行能力。

## 当前实例验收状态

2026-08-03 已在实际 Ubuntu 24.04.4 x86_64 ECS 上完成 ROS 2 Jazzy、锁定 GLIM、CPython 3.12
分析环境、PDAL/GDAL 和 PotreeConverter 安装。先用一份历史真巡检 bag 跑通兼容链，再用现役狗
新录制的原生 PointCloud2/IMU bag 跑通无需历史转换的完整链路：输入哈希核对、GLIM dump、PLY、
Potree 和带坐标总览均成功。原生静态烟测证据见
`docs/current/evidence/native_pointcloud2_cloud_mapping_smoke_20260803.json`。该结论证明云端离线
worker 可运行，不代表现场采集电脑、机器狗安装外参或运动巡检已经验收。

## 云端启用前验收

1. 所有锁定安装器生成有效回执；
2. 使用一份已有封存 bag 完成 GLIM 端到端回放；
3. 成功导出 PLY/PCD、二维总览、Potree资源和轨迹；
4. 输入 bag 与所有输出文件哈希可追溯；
5. 重复运行得到一致的合同和版本身份；
6. 断网/进程中断不会损坏已封存原始数据；
7. 8765 和 ROS DDS 端口未暴露公网；
8. 未经人工确认，云端服务不能直接下发机器狗。
