# 厂商内置避障 API —— 参考资料,不是可运行代码

> **为什么归档而不是删除**:这三个文件在巡检链上零引用,原本按"零引用即删除"处理(commit `1a1cf67`)。
> 2026-08-01 在真机上复核后**撤回该删除** —— 它们记录了宇树 SDK 提供的避障接口,
> 是第 2 步(自动避障)唯一的现成资料。

---

## ⚠️ 先说清楚:这些代码在狗上跑不了

2026-08-01 真机核验(Go2 U2,`192.168.123.18`):

| 文件 | 状态 | 证据 |
|---|---|---|
| `enable_oa_only.py` | **跑不了** | 它写死 `SDK_PATH="/home/unitree/unitree_sdk2_python"`,该目录**不存在**;`unitree_sdk2py` 模块在整台狗上**未安装**(`pip` 环境中也没有) |
| `oa_cpp_test.cpp` | **从没编译成功** | `cpp_tools/go2_oa_cpp_test/build/` 里只有 `CMakeCache.txt`,没有任何产物 |

**所以它们是没做完的实验,不是"能用的方案"。** 留下的价值是**接口清单**。

## ⚠️⚠️ `oa_cpp_test.cpp` 会让狗走起来

```cpp
ret = client.Move(0.5f, 0.0f, 0.0f);        // 0.5 m/s 前进
std::this_thread::sleep_for(std::chrono::seconds(1));   // 持续 1 秒
```

**不要在没人看着、没有场地的情况下编译运行它。**

---

## 它们记录的接口(这才是留下的理由)

```cpp
#include <unitree/robot/go2/obstacles_avoid/obstacles_avoid_client.hpp>

ObstaclesAvoidClient client;
client.SetTimeout(3.0f);
client.Init();

client.SwitchSet(true);                 // 开/关 厂商内置避障
client.SwitchGet();                     // 读当前开关状态(只读,安全)
client.UseRemoteCommandFromApi(true);   // true  = 避障开着,同时接受 API 速度指令
                                        // false = 避障开着,指令来自遥控器
client.Move(vx, vy, vyaw);              // 带避障地走
```

`enable_oa_only.py` 做的是 `SwitchSet(True)` + `UseRemoteCommandFromApi(False)`
—— **等价于遥控器上短按 A**。

---

## 用户提供的真实使用方式(2026-08-01)

> 遥控器**长按 Y** = 解除避障
> **短按 A** = 开启避障
> **开机自动开启避障**
> 确实是狗本身(厂商)的避障

**这条信息很重要**,因为它意味着:

## ❓ 待解:巡检时到底有几套避障在跑

**已知**:
- 厂商避障**开机默认开启**(用户确认)
- 巡检链自己还有一层 ROS 安全层(`unitree_safe_cmd_node.py`,ROI 盒子 + 数点 + 二值停)
- 巡检发指令走的是 `SportClient.Move()`(`go2_sdk2_udp_receiver.cpp:219`),
  **不是** `ObstaclesAvoidClient.Move()`

**未知**:
1. 厂商避障开着的时候,会不会拦截/修改 `SportClient.Move()` 发出的速度?
2. 如果会 —— 那巡检期间是**两套避障叠加**,现场看到的"狗停下来"可能根本不是我们那层 ROI 触发的
3. 如果不会 —— 那巡检期间厂商避障形同虚设,只有 ROI 那层在起作用

**怎么查(安全,不让狗动)**:写一个只调 `SwitchGet()` 的 C++ 探针,
用已编译好的 `libunitree_sdk2.a`,读出巡检前/巡检中的开关状态。
`SwitchGet` 是纯读接口,不发运动指令。

**为什么必须查清楚**:这决定第 2 步避障方案的起点 ——
是"在厂商避障之上做路径规划",还是"从零做避障"。两者工作量差一个数量级。

---

## 与第 2 步的关系

用户第 2 步的需求是"**保持 50-70cm,平滑绕行**"。

现在巡检的 ROI 层是**纯二值**的:盒子里 ≥12 个点 → 速度归零;连续 5 帧干净 → 恢复。
**没有减速,没有绕行**。

厂商 `ObstaclesAvoidClient` 提供的是**带避障的 Move** —— 理论上正是需要的能力。
但它的避障用的是狗自带的深度相机,不是 Livox 雷达,
**探测范围、最小间距是否可调、和固定路线跟随怎么配合,全部未验证。**

这些是第 2 步开工前必须先答的问题。
