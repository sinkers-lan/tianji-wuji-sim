# 天机双臂、舞肌 2.2 与推理系统

**模型预测动作，`robot-inference` 决定每拍执行哪条，仿真器或真机执行并返回反馈。** 推理面板选定执行环境后，只连接一套后端。

| 入口 | 目标角来源 | 需要模型服务 | 执行者 |
| --- | --- | --- | --- |
| 面板「打开仿真窗口」 | 只预览，时间轴停止 | 否 | Isaac Sim 视口 |
| 在 Isaac Sim 点 Play | 场景预设目标 | 否 | PhysX |
| 离线回放抓杯轨迹 | 录制的关节指令，默认读取 `action` | 否 | PhysX |
| 面板「开始仿真推理」 | 模型根据仿真画面和实际关节角生成的动作块 | 是 | PhysX |
| 真机推理和 DAgger | 模型动作块，接管期间使用人工目标 | 是 | 天机和舞肌硬件 |

## 真机和仿真怎样共享推理

```mermaid
flowchart TB
    subgraph client["robot-inference"]
        panel["面板选择模型、权重、执行环境"]
        policy["PI05 / GR00T / Phoenix 适配器"]
        loop["共享控制循环 · RTC、限位、插值"]
        sim["仿真会话 · 仿真时钟"]
        real["真机会话 · 实际时钟"]
        panel --> policy
        policy <-->|"观测与动作块"| loop
        loop <-->|"选仿真"| sim
        loop <-->|"选真机"| real
    end
    policy <--> server["独立模型服务"]
    sim <-->|"目标角、反馈、RGB"| isaac["tianji-wuji-sim · IsaacBackend / PhysX"]
    real <-->|"目标角、反馈、RGB"| devices["硬件驱动与相机"]
```

- **面板和模型**。外部仓库的 `ui/panel.py` 管理启动和停止，`policies/selection.py` 识别检查点，`policies/base.py` 选择适配器。只有开始推理后，仿真会话才会请求模型动作。
- **控制循环**。`control/loop.py` 中的 `run_control_loop()` 按会话时钟调度请求和换块，调用 `control/limiter.py` 和 `control/interpolation.py` 生成下发目标。真机会话由 `control/session.py` 创建，仿真会话由 `control/simulation.py` 创建。人工接管和真机录制仅用于真机会话。
- **仿真进程**。面板通过 `ui/sim_client.py` 与 `simulation_worker.py` 通信。预览只加载选中的 USD。启动推理时，`simulation_entry.py` 根据权重和运行选项建立会话，本仓库的 [run_sim.py](run_sim.py) 在同一进程中重载场景并准备相机和关节接口。

## 仿真接口

[IsaacBackend](sim_inference.py) 提供 `current()`、`images()`、`write(command, dt)`、`limits` 和 `targets`。初始化时按名称核对 54 个关节，分为左臂 7 轴、左手 20 轴、右臂 7 轴、右手 20 轴。共享接口中机械臂用度，手指用弧度，写入 PhysX 时统一转换为弧度。单侧策略运行时另一侧保持初始目标。

头部 RGB 为 1280 × 720，左右腕均为 640 × 480。当前仿真会话将头部完整画面缩放到 640 × 480，宽高比会改变。模型适配器选择所需视角和关节组。

以 15 Hz 咖啡策略为例，控制循环按 90 Hz 写入目标，每个模型步插成 6 次写入。场景按 120 Hz 计算物理响应，平均每个模型步有 8 个物理步。这里的频率按仿真时间计算，策略频率和重规划间隔以所选会话为准。

## 场景和离线回放

[基础场景](workspace_pi05.usda) 在每个物理步前通过 ScriptNode 调用[双臂关节阻抗](tools/coffee_joint_impedance.py)。首次使用需[安装天机离线计算模块](README.md#控制与来源)。修改阻抗模块或 [USD 控制脚本](pi05_graph_controller.py) 后，运行 [build_pi05_scene.py](build_pi05_scene.py) 重新生成场景。

[咖啡轨迹回放](tools/coffee_action_replay.py)直接调用相同的阻抗计算。对齐的 NPZ 按 30 Hz 给目标，原始 rollout 按记录的发送时间取目标。纸杯或机身挡住手指时，实际关节角可能偏离目标角。详见[咖啡场景说明](COFFEE_SCENE.md)。
