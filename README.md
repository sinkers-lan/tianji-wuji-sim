# 天机双臂与舞肌手 Isaac Sim 仿真

## 1. 打开干净的仿真场景

在 Isaac Sim 6.0 中用 **File → Open** 打开 [`workspace_pi05_cameras.usda`](workspace_pi05_cameras.usda)。

- 场景包含天机双臂、舞肌 2.2 双手、头部和双腕 RGB 相机、750 mm 高的桌面和三面围挡。桌面是空的，场景里也没有录制回放或预设运动轨迹。
- 双臂从 `af9407e` 记录的实机初始角度开始，手指使用模型的初始姿态。只查看模型和安装位置时，打开场景即可。
- 需要查看物理仿真时点 **Play**。如果出现 **ScriptNode Warning**，可在信任本仓库的前提下为当前会话启用脚本节点。内嵌的 Action Graph 只应用重力补偿和阻尼，关节维持初始驱动目标，无需启动 PI05 服务。
- 默认从全局第三视角查看。也可从视口的 **Perspective** 菜单切到头部或任一腕部相机。

## 2. 运行 PI05 抓放推理

推理脚本会自动加载抓放场景，桌面上有红苹果、绿盘和黑色垫块。打开这个 USD 可以先查看物品的位置。在 Isaac Sim 里点 **Play** 会启动场景物理，策略推理由下面的命令启动。 [抓放场景 `workspace_pi05_pick_place.usda`](workspace_pi05_pick_place.usda)

`run_pi05_sim.py` 打开带相机的场景，从头部和右腕获取 RGB，并以弧度读取右臂 7 轴、右手 20 轴。它通过本机 WebSocket 调用现有 PI05 权重，将返回的绝对角度目标写给 PhysX。场景内的重力补偿和阻尼继续生效。左臂和左手沿用场景的驱动目标。

在 Casbot 上从本仓库目录运行下列命令。如果已经安装客户端依赖，可跳过 pip 命令。

```bash
systemctl --user start wuji-pi05
ISAAC_SIM_ROOT="$HOME/isaacsim-6.0.0"
OPENPI_ROOT="$HOME/wuji-openpi"
PI05_DEPS="$HOME/.local/share/tianji-wuji-sim/python"
env -u PYTHONPATH -u LD_LIBRARY_PATH -u CONDA_PREFIX \
  "$ISAAC_SIM_ROOT/python.sh" -m pip install --target "$PI05_DEPS" "msgpack==1.1.2"
env -u LD_LIBRARY_PATH -u CONDA_PREFIX \
  PYTHONPATH="$PI05_DEPS:$OPENPI_ROOT/packages/openpi-client/src" \
  "$ISAAC_SIM_ROOT/python.sh" run_pi05_sim.py --gui --steps 150
```

命令会自动开始第一轮，从第三视角观看 5 秒仿真动作。只想测试服务和检查动作形状时，从最后一行去掉 `--gui --steps 150`，脚本会在后台调用一次推理。使用支持 RTC 的 PI05 服务时，默认每 20 个控制步取一次新观测，后台推理期间继续执行已有动作，再按观测时刻对齐并衔接新动作。如果已有动作执行完而新结果还没到，仿真会等到回复。结束后窗口停在最后一帧。

在窗口里的 **PI05 Runner** 面板点击 **Run again**，会将机器人和物品恢复到初始状态，并在同一个 Isaac Sim 窗口、沿用当前观察视角再执行一轮。连续试验期间请保留 PI05 推理服务。

每轮开始前可选择右臂控制方式。**Joint impedance** 沿用场景的阻抗驱动。**Position (measured tracking)** 在同一个 PhysX 位置驱动前加入按实机位置模式录包拟合的逐轴命令滞后。命令行可用 `--arm-mode position` 选择。该参数来自右臂速度和加速度均设为 100% 的录包。J2 的运动样本不足，使用其他轴的延迟中位数。该设置只拟合角度跟踪，接触响应和实机力矩限制仍待核实。

### 抓放物品

以 LeRobot 录制 `20261118_164904_948090` 的首帧为初始摆放参考，用头部相机内参与安装关系反投影到 0.75 m 高的桌面。根据右手三点触桌回放，机械臂、手与相机总成在落地立柱上的安装高度整体下调 13.5 mm。绿盘尺寸也与另外 17 张盘沿清晰的录制首帧交叉核对。

| 物品 | 仿真尺寸 | 物理设置 |
| --- | --- | --- |
| 红苹果 | 宽 8.6 cm，高 7.9 cm | 可抓取刚体，按轻质塑料暂估 30 g，静摩擦系数 1.0，动摩擦系数 0.8 |
| 绿盘 | 外径 25.6 cm，盘沿高 1.2 cm | 固定，保留凹形内面和盘沿碰撞 |
| 黑色垫块 | 宽 13.7 cm，深 19.2 cm，高 6.5 cm | 固定，苹果从垫块上开始 |

## 场景文件与装配图层

| 文件 | 用途 |
| --- | --- |
| [`workspace_pi05_cameras.usda`](workspace_pi05_cameras.usda) | 干净场景入口，包含空桌面、机器人和三路 RGB 相机。 |
| [`workspace_pi05_pick_place.usda`](workspace_pi05_pick_place.usda) | 在干净场景上加载抓放物品，供 PI05 推理使用。 |
| [`workspace_pi05.usda`](workspace_pi05.usda) | 基础仿真入口，内嵌重力补偿和阻尼控制。 |
| [`workspace_wuji_hand_2_2.usda`](workspace_wuji_hand_2_2.usda) | 将官方 2.2 左右手装到双腕，并设置手指驱动与接触材质。 |
| [`workspace_pi05_impedance.usda`](workspace_pi05_impedance.usda) | 定义 PI05 对应的关节刚度与末端负载质量和质心。 |
| [`workspace_measured_arms.usda`](workspace_measured_arms.usda) | 保存录制推导出的双臂初始关节角、驱动目标和对应的连杆姿态。 |
| [`workspace_factory_robot.usda`](workspace_factory_robot.usda) | 装配舞肌双手，定义机械臂的质量、惯量、关节限位和碰撞形状。 |
| [`workspace_appearance.usda`](workspace_appearance.usda) | 定义场景材质和安装高度，并载入机器人、桌面和围挡。 |

2.2 双手装配引用 `official_wuji_2_2/` 里的模型。移动或复制场景时请保留整个目录结构，图层和模型通过相对路径引用。 [基础场景 `robot_workspace_wall_aligned_full_column.usdc`](robot_workspace_wall_aligned_full_column.usdc)

### RGB 相机预览

头部相机固定在机架上，双腕相机随各自的末端连杆运动。光心和朝向来自安装关系，焦距、主点和畸变参数来自驱动报告。 [ROS CameraInfo](camera_rgb_driver_info.json)

双手保留当前 2.2 版安装关系。左右腕部相机支架更新为 v8：去掉原来的 20 mm 后退台阶，伸出长度累计缩短 17.11 mm，夹角为 0°；左支架与右支架镜像。相机外观、碰撞网格和 RGB 光学坐标系随支架一起更新。腕部 RGB 预览保留各自的原始画面方向。

左右 STEP 和设计参数见 [`assets/wrist_camera_brackets_v8/`](assets/wrist_camera_brackets_v8/README.md)。

![v8 支架与手、机械臂的侧面安装效果](camera_preview/wrist_brackets_v8.png)

下图取自干净场景的初始姿态，使用当前腕部安装关系和空桌面。头部原图为 1280×720，双腕原图均为 640×480。 [头部](camera_preview/head.png) · [左腕](camera_preview/left_wrist.png) · [右腕](camera_preview/right_wrist.png)

![上方为头部画面，下方依次为左腕和右腕画面](camera_preview/rgb_camera_views.jpg)

三路相机都使用 4 cm 的近裁剪距离，以避开 CAD 相机外壳造成的遮挡。光心前 4 cm 内的物体会被裁掉。

### 控制与来源

右臂使用 PI05 部署的刚度、阻尼比例和末端质量与质心。左臂使用同样的阻抗比例及左臂自己的负载配置。阻尼根据初始姿态下的各关节惯量近似计算，末端惯量采用等效质量近似。

`build_pi05_scene.py` 使用当前装配与初始位图层生成两个 PI05 USD 图层，并将 `pi05_graph_controller.py` 的源码嵌入场景入口。第一代舞肌手模型的授权文件位于 `official_wuji/LICENSE`。 [Wuji Technology 模型来源](https://github.com/wuji-technology/wuji-description/tree/4feaeb69bac8e06325b090abfbb3d784a5a9194a)

### Wuji Hand 2.2

PI05 场景加载 [`workspace_wuji_hand_2_2.usda`](workspace_wuji_hand_2_2.usda)。双手用 [wuji-sim 的 Isaac Lab 配置](https://github.com/wuji-technology/wuji-sim/tree/af850cabfcd1b4e84b259d8930783c992263607a)指定的 `wuji-hand2-2-description==2026.11.18` Glove 版 USD，原始左右手文件和 MIT 授权在 `official_wuji_2_2/`。

2.2 自带腕部转接座和五指触觉垫，转接座的安装面与腕部相机支架外侧贴合。相机支架和相机位置照旧。腕部仍沿用已有的等效惯量，2.2 转接座的实体安装和整套腕部负载待实测确认。

双手沿用官方关节限位和碰撞过滤，关节 PD、等效电机惯量及力矩限制按 wuji-sim 的 MIT 示例设置。手部接触材质的静、动摩擦均为 0.7，触觉垫使用源资产的刚体碰撞。主场景保留原有 PhysX 时间步和机械臂控制。

![抓放场景中的 Wuji Hand 2.2 Glove 右手](camera_preview/wuji_hand_2_2_detail.jpg)

现有 PI05 权重使用一代手数据。本分支按解剖关节顺序映射到 2.2，并转换四个非拇指 MCP 侧摆轴的符号。这一映射用于仿真联调，两代的关节零点、行程和抓放效果仍需验证。
