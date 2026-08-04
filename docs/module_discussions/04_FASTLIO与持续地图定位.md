# 模块四：FAST-LIO与持续地图定位

## 用人话说

FAST-LIO告诉狗“刚才走了多少”，持续地图定位告诉狗“现在在整个正式场地哪里”。两者结合，才能既平滑又不会走远后漂出路线。

## 输入和输出

输入：实时MID-360点云、IMU、验证过的安装外参、FAST-LIO里程计、稳定定位地图和起步区域。  
输出：`odom -> base_link`、`map -> odom`、全局位姿、定位状态、置信度、失效和恢复事件。

## 当前代码

- `src/FAST_LIO/`
- `src/go2_map_manager/src/calibrated_cloud_transformer.cpp`
- `src/go2_map_manager/src/continuous_map_localizer.cpp`
- `src/go2_map_manager/include/go2_map_manager/localization_core.hpp`
- `src/go2_map_manager/config/continuous_map_localizer.yaml`
- `tools/benchmark_localization.py`

## 当前状态

- FAST-LIO真机源和静止收敛门已经做过候选静态验证；
- 坐标转换和持续定位C++节点已经实现；
- 历史数据回放证明了拒绝歧义和厘米级内部重复性，但不是外部真值；
- 没有新的合格正式地图；
- 六次独立摆放、长路线持续纠偏和真实LOST恢复尚未真机验收；
- `continuous_map_localizer.cpp`超过1000行，搜索、匹配、质量状态和ROS适配需要评估是否继续拆分。

## 本模块必须聊清楚

1. `map -> odom -> base_link`分别是什么意思；
2. 狗开机后被搬动为什么不能移动搜索区域；
3. 宽松起步区如何自动找位置和yaw；
4. NDT、GICP/VGICP各自负责什么，如何A/B；
5. 巡检中2～5Hz怎样持续纠偏；
6. 退化、歧义、跳变、DEGRADED、LOST和恢复；
7. 为什么不能用自己的里程计自证定位准确。

## 不属于本模块

不生成正式地图；不决定巡检路线；不直接绕障或控制狗；不在每次开始时清零odometry。

## 完成标准

至少六次有明显位置/yaw差异的摆放均在5秒内可信定位，外部P95不大于15厘米/2度；持续匹配2～5Hz；真实LOST后15秒内恢复且不盲走、不跳变。

## 复制给新窗口的开场提示

> 请先阅读 `docs/module_discussions/00_总说明_先看.md`、本文件、`docs/current/06_continuous_localization_contract_20260802.md` 和相关代码。当前只讨论，不修改代码。请先用生活化例子讲清FAST-LIO和地图定位的区别，再核对初始搜索、持续纠偏、失效和恢复的代码与验收，明确哪些只是历史回放、哪些必须用外部真值真机验证。

