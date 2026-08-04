# 模块六：现场工作台、SaaS、Z1Pro与部署

## 用人话说

这个模块把前五个技术模块变成现场人员和日常业务真正能使用的产品：人能看到真实状态、知道下一步做什么；SaaS能下任务、看结果；相机证据与任务绑定；软件和地图能安全下发与回滚。

## 输入和输出

输入：所有模块的稳定状态/API、实时预览、地图产物、任务、相机流和部署回执。
输出：现场操作流程、SaaS状态/命令、地图审阅和发布请求、视频/图片证据、下发/激活/回滚结果。

## 当前代码

- `apps/go2_site_console/frontend/`
- `apps/go2_site_console/backend/server.py`
- `scripts/go2_saas_agent.py`
- `scripts/go2_camera_*.sh`
- `scripts/z1pro_capture.sh`
- `services/go2_mapping_pipeline/go2_mapping_pipeline/deployment.py`
- `tools/rollout_runtime_release.py`
- `deploy/robot_humble/`

## 当前状态

- 工作台已有连接、采集、实时点云、标定、审阅、路线等页面骨架和生产构建；
- 页面曾出现无狗数据、准备录制和倒数0卡死，说明状态机与真实worker仍未产品化完成；
- 后端`server.py`超过2100行，同时承担会话、地图、审阅和发布，边界不合格；
- Z1Pro已切为生产默认并完成静态媒体复验；
- SaaS快速命令候选已写，但生产仍运行旧5秒轮询链；
- 云端worker、下发和回滚有候选代码，未完成完整生产联调。

## 本模块必须聊清楚

1. 现场人员从连接狗到地图激活的每一页和每个按钮；
2. 等待、超时、失败、刷新和断线如何恢复，不能再卡死；
3. 二维轨迹和真实三维点云如何联动；
4. 哪些运行在狗、Mac、阿里云和Gogoguard SaaS；
5. SaaS复用账号、任务、命令、心跳和媒体的边界；
6. Z1Pro怎样绑定巡检、地图、路线和时间；
7. Site Console Gateway怎样拆小，不能直接执行SLAM和运动；
8. 地图/运行时代码怎样原子下发、静态验收和回滚。

## 不属于本模块

不重新发明GLIM、定位或MPPI算法；工作台不能直接发速度、直接改PCD或绕过发布门。

## 完成标准

不了解ROS的人不经开发者口头指导完成完整交付；所有等待有终态和恢复出口；SaaS、相机、地图、路线和任务身份一致；生产部署失败可恢复且不产生非零运动。

## 复制给新窗口的开场提示

> 请先阅读 `docs/module_discussions/00_总说明_先看.md`、本文件、`docs/current/04_site_console_product_decision_20260802.md`、`docs/current/05_site_console_interaction_spec_20260802.md` 和相关代码。当前只讨论，不修改代码。请从现场人员和SaaS用户视角完整梳理页面、状态、异常、相机、部署和回滚，并指出当前前后端为何会卡住、哪些职责应从2100行Gateway中拆出去。
