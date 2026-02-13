# C组核心代码全流程与 D组 (MAVSDK) 对接架构书

**致：** C组 (规控) & D组 (仿真)  
**场景：** AirSim + Unreal Engine 5  
**核心接口库：** mavsdk (Python)  
**数据源：** UMich Wind-Field Dataset

---

## 一、 项目代码文件结构 (建议)

为了不让代码乱成一锅粥，建议 C 组交付给 D 组的代码包采用如下结构：

```
Project_SkyPatrol/
├── data/                          # [C1负责] 数据存放
│   ├── umich_wind_data.dat        # 原始风场文件
│   ├── processed_map.npy          # 提取出的障碍物栅格
│   └── processed_wind.npy         # 提取出的风场矢量
├── algorithms/                    # [C组核心算法库]
│   ├── __init__.py
│   ├── global_planner.py          # [C1] Hybrid A* 实现
│   ├── local_controller.py        # [C3] MPPI / NMPC 实现
│   └── energy_model.py            # [C1] 能耗估算模型
├── main_simulation.py             # [D组负责] MAVSDK 主控脚本 (调用上面的算法)
└── tools/
    └── data_converter.py          # [C1] 数据预处理脚本
```

## 二、 C组代码全流程拆解 (Step-by-Step)

你们的工作流分为 **“离线准备 (Offline)”** 和 **“在线运行 (Online)”** 两个阶段。

### 阶段 1：离线数据预处理 (C1 负责)

**目标：** 把密歇根大学的 `.dat` 乱码变成算法能读懂的 `.npy` 文件。

- **输入：** `umich_wind_data.dat`
- **动作：** 编写 `tools/data_converter.py`。
  1. **解析：** 读取 dat 文件，解析出 x, y, z 坐标和 vx, vy, vz 风速。
  2. **提取地图 (Map Extraction)：** 利用我之前给你的逻辑（风速≈0即为墙），生成 `processed_map.npy` (0/1 矩阵)。
  3. **格式化风场：** 将风速整理为网格数据，生成 `processed_wind.npy`。
- **输出：** 两个 `.npy` 文件，供后续规划使用。

### 阶段 2：全局路径规划 (C1 负责)

**目标：** 在起飞前，算出一条“顺风省电”的参考轨迹。

- **输入：** `processed_map.npy`, `processed_wind.npy`, 起点 A, 终点 B。
- **动作：** 编写 `algorithms/global_planner.py`。
  1. **加载数据：** 读取地图和风场。
  2. **运行 Hybrid A*：** 搜索出一条最优路径。
  3. **平滑化 (Smoothing)：** 使用 B-Spline (B样条) 将离散点变平滑。
- **输出接口：**
  ```python
  def plan_mission(start, end):
      # ... 算法逻辑 ...
      return waypoints  # 格式: [(x, y, z, target_velocity), ...]
  ```

### 阶段 3：在线实时控制 (C3/C2 负责) —— 最核心部分

**目标：** 在飞机飞的过程中，每 50ms 调整一次姿态，抗风避障。

- **输入：**
  * 当前无人机状态 (位置, 速度, 姿态) —— 来自 MAVSDK
  * 局部雷达/激光点云 (感知到的障碍物) —— 来自 AirSim API
  * 局部风场读数 (假设机载风速计) —— 来自 AirSim API
- **动作：** 编写 `algorithms/local_controller.py`。
  1. **MPPI 预测：** 基于当前状态，预测未来 1秒 的 2000 条轨迹。
  2. **优选：** 选出 Cost 最低的一条。
  3. **输出指令：** 计算出下一步的 **期望速度 (vx, vy, vz)** 或 **期望姿态 (roll, pitch, yaw)**。
- **输出接口：**
  ```python
  def calculate_control(current_state, sensor_data, target_waypoint):
      # ... MPPI 逻辑 ...
      return velocity_cmd  # 格式: [vx, vy, vz, yaw_rate]
  ```

---

## 三、 C组与 D组 (MAVSDK) 的对接逻辑

这是很多团队最容易“打架”的地方。D 组写的是主流程 (Main Loop)，你们 C 组是提供 **“大脑插件”**。

**D组的 `main_simulation.py` 伪代码 (建议直接发给D组看)：**

```python
import asyncio
from mavsdk import System
from mavsdk.offboard import (OffboardError, VelocityNedYaw)

# 导入 C 组写的算法库
from algorithms.global_planner import GlobalPlanner
from algorithms.local_controller import LocalController

async def run():
    # 1. 初始化 MAVSDK 连接 AirSim
    drone = System()
    await drone.connect(system_address="udp://:14540")

    # 2. [C1工作] 离线规划任务
    planner = GlobalPlanner(map_file="data/processed_map.npy")
    # 算出一条顺风路
    mission_waypoints = planner.plan_mission(start=[0,0,0], end=[100,50,-20]) 

    # 3. 起飞
    await drone.action.arm()
    await drone.action.takeoff()

    # 4. 启动 Offboard 模式 (允许代码接管控制权)
    # MAVSDK 要求必须先发数据流才能切换模式
    await drone.offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, 0.0))
    await drone.offboard.start()

    # 5. [C3工作] 进入实时控制循环 (While Loop)
    controller = LocalController()
    current_wp_index = 0
    while current_wp_index < len(mission_waypoints):
        # A. 获取飞机当前状态 (D组负责从 MAVSDK 读)
        async for position in drone.telemetry.position():
            curr_pos = [position.latitude_deg, position.longitude_deg, position.relative_altitude_m]
            break
        async for velocity in drone.telemetry.velocity_ned():
            curr_vel = [velocity.north_m_s, velocity.east_m_s, velocity.down_m_s]
            break

        # B. [关键对接点] 调用 C3 的控制算法
        # 告诉算法：我在哪，我要去哪，周围有啥(传感器数据)
        target_wp = mission_waypoints[current_wp_index]
        # *** MPPI 核心计算 ***
        # C组的算法在这里运行，算出下一步该怎么飞
        cmd_vel = controller.calculate_control(curr_pos, curr_vel, target_wp) 

        # C. 发送指令给 AirSim (D组负责发)
        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(cmd_vel[0], cmd_vel[1], cmd_vel[2], cmd_vel[3])
        )

        # 判断是否到达当前路点
        if dist(curr_pos, target_wp) < 1.0:
            current_wp_index += 1

        await asyncio.sleep(0.05) # 20Hz 控制频率

if __name__ == "__main__":
    loop = asyncio.get_event_loop()
    loop.run_until_complete(run())
```

---

## 四、 C组各成员具体任务分配

为了让这个流程跑通，你需要给组员下达非常具体的死命令：

### C1 组长 (你)
- **任务 1：** 写好 `tools/data_converter.py`。这周必须把密歇根的数据变成 `.npy`，并发群里。
- **任务 2：** 写好 `GlobalPlanner` 类。提供一个 `plan_mission(start, end)` 函数，哪怕里面暂时只是个简单的直线规划，也要先给 D 组这个接口，让他们能跑通流程。后续你再把 Hybrid A* 填进去。

### C3 控制工程师
- **任务：** 写好 `LocalController` 类。
- **输入：** 必须接受 `(current_pos, current_vel, target_pos)`。
- **输出：** 必须返回 `(vx, vy, vz, yaw_rate)`。
- **注意：** 告诉他，一开始不要上 GPU/MPPI，先写一个简单的 **PID 控制器** 占位。等流程跑通了，再替换成 MPPI 算法。

### C2 RL工程师
- **任务：** 暂时作为 C3 的辅助。
- **工作：** 在 MPPI 搞不定的时候（比如极度复杂的动态避障），提供一个 `Emergency_Policy` 网络。
- **接口：** 他的模型需要能被 C3 的 `LocalController` 调用。

---

## 五、 避坑指南 (D组一定会问你的问题)

1.  **坐标系问题 (Coordinate System)：**
    - AirSim/MAVSDK：默认使用 **NED (北东地)** 坐标系。X是北，Y是东，Z是向下（向下为正！）。
    - UMich 数据集：可能是标准的笛卡尔坐标系 (Z向上)。
    - **你的责任：** C1 在做 `data_converter` 时，务必把 Z 轴反转！否则飞机以为自己在往天上飞，其实是往地里钻。

2.  **控制频率 (Frequency)：**
    - MAVSDK-Python 因为是基于 gRPC 的，通信有延迟。
    - **建议：** 控制循环不要超过 20Hz - 30Hz。如果设太高（比如 100Hz），指令会堵塞，飞机动作会一卡一卡的。

3.  **风怎么加到仿真里？**
    - C1 只是“算出”了顺风路。
    - **D组必须做的事：** D组需要在 AirSim 的 `settings.json` 或者通过 API 把风场真的加上去。否则你的算法觉得是顺风，结果仿真环境里没风，那“省电”的实验数据就对不上了。
    - 简便方法： 让 D 组写个脚本，每隔几秒读