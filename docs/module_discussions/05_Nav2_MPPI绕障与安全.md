# 模块五：Nav2、MPPI、绕障与最终安全

## 用人话说

这个模块在已知狗的位置和固定路线后，决定这一刻向前、横移和转向多少；眼前有临时障碍时选择可通行一侧；任何关键数据异常时由独立安全门强制停车。

## 输入和输出

输入：可信map位姿、正式固定路线、实时局部点云/代价图、禁入区、Go2状态和任务授权。
输出：Nav2路径状态、MPPI候选运动、平滑 `vx/vy/wz`、绕障状态、最终安全速度和StopMove事件。

## 当前代码

- `src/go2_nav2_runtime/`
- `src/go2_nav2_interfaces/`
- `src/go2_fastlio_patrol/go2_fastlio_patrol/safety_core.py`
- `src/go2_fastlio_patrol/go2_fastlio_patrol/unitree_safe_cmd_node.py`
- `src/go2_cmd_vel_bridge/`
- `deploy/systemd_user/go2-active-map-runtime.service`

## 当前状态

- 正式决策已经固定为Nav2 `FollowPath + MPPI Omni`；
- 候选启动链已经接入持续定位、controller server、velocity smoother、Collision Monitor、最终安全和Unitree桥；
- 无硬件输出的隔离整栈曾进入TRACKING并保持全部零指令；
- 生产同链可观测已在源码中补齐：记录Nav2原始、平滑、Collision Monitor和最终安全四级速度，同时记录定位、点云元数据、运行授权、安全原因、Unitree `StopMove` 结果、CPU和温度；
- 日志有单文件上限、保留数量、剩余空间门和可写状态；静态验收会拒绝缺失或停更的轨迹、性能或SDK日志；
- 运行授权也依赖黑匣的10 Hz可写心跳：连续0.50秒没有新鲜心跳、无法写入或地图绑定不同时会撤销运动授权，并由最终安全链继续归零；
- 诊断工具能按同一运行绑定生成带输入文件SHA-256的可执行报告，指出指令是在平滑、碰撞监视还是最终安全门被归零；
- 固定安装外参已按机器人/Lei达身份冻结为可生产加载文件；第一份符合v2合同的正式走场包、正式地图/release仍未产生；
- 真狗生产目前仍是旧waypoint follower链；2026-08-04尝试连接现役Orin时网络不可达，上述新增可观测代码尚未做ARM64干净构建、部署或真机回执；
- MPPI跟线、局部绕障、资源预算和所有断流停车尚未完成运动真机验收；
- 旧waypoint follower只作为回滚和对比，不作为新生产控制器。

## 本模块必须聊清楚

1. FollowPath、MPPI、局部代价图、短程规划器和Collision Monitor分别干什么；
2. 固定路线和临时绕行路径的关系；
3. Go2的前进、横移、转向怎样映射到MPPI Omni；
4. 发现、进入绕行和强停的距离；
5. 左通、右通、两侧通、两侧堵、行人横穿的行为；
6. 点云、定位、命令、地图身份、授权和UDP断流的停车时限；
7. 快速 `startPatrol` 怎样只读后台已维护状态。

## 不属于本模块

不生成地图；不改变雷达外参；不移动正式路线；不依赖SaaS网络做最后刹车。

## 完成标准

真实SaaS开始到合法非零速度小于3秒；路线外部横向P95不大于15厘米；可绕场景0.75秒内向开放侧形成有效动作、净空至少35厘米；不可绕就停；关键断流在规定时间内三轴归零并触发正确StopMove。

## 复制给新窗口的开场提示

> 请先阅读 `docs/module_discussions/00_总说明_先看.md`、本文件、`docs/current/08_fast_start_contract_20260802.md`、Nav2配置和相关代码。当前只讨论，不修改代码。请把Nav2、MPPI、短程绕行、Collision Monitor、最终安全门和Unitree SDK的分工讲清楚，核对当前候选链到底接到了哪里，并设计可量化的真机跟线、绕障和断流验收。
