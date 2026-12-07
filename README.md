# 天机双臂与舞肌手 Isaac Sim 仿真

## 1. 打开干净的仿真场景

在 Isaac Sim 6.0 中用 **File → Open** 打开 [`workspace_pi05_cameras.usda`](workspace_pi05_cameras.usda)。

- 场景包含天机双臂、舞肌一代双手、头部和双腕 RGB 相机、750 mm 高的桌面和三面围挡。桌面是空的，场景里也没有录制回放或预设运动轨迹。
- 机器人总成在立柱上的安装高度下调了 13.5 mm，与二代手场景一致。桌面高度为 750 mm。
- 右臂初始角度取自 53 段原始 LeRobot 录制首帧的逐关节中位数，左臂按机器人左右对称面镜像。手指采用模型的初始姿态。只查看模型和安装位置时，打开场景即可。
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

命令会自动开始第一轮，从第三视角观看 5 秒仿真动作。只想测试服务和检查动作形状时，从最后一行去掉 `--gui --steps 150`，脚本会在后台调用一次推理。使用支持 RTC 的 PI05 服务时，默认每 20 个控制步取一次新观测。头部和右腕 RGB 相机在到达观测姿势的控制步同步出图，两张图与该步的关节反馈配对。后台推理期间继续执行已有动作，再按观测时刻对齐并衔接新动作。如果已有动作执行完而新结果还没到，仿真会等到回复。结束后窗口停在最后一帧。

在窗口里的 **PI05 Runner** 面板点击 **Run again**，会将机器人和物品恢复到初始状态，并在同一个 Isaac Sim 窗口、沿用当前观察视角再执行一轮。连续试验期间请保留 PI05 推理服务。

勾选 **Limit arm and hand command steps** 时，右臂 7 轴按同一比例接近目标，每轴每帧最多 0.375°，右手各轴每帧最多 0.015 rad。RTC 使用同一段经过限速的后续目标衔接动作，观测里的关节角来自仿真反馈。取消勾选后点击 **Run again**，右臂和右手直接使用关节角度范围内的目标。命令行可用 `--no-rate-limit` 选择同样的设置。

每轮开始前可选择右臂控制方式。**Tianji PD** 使用天机公开的 PD 阻尼换算。位置目标直接取限位、限速后的角度；目标速度由这份角度的滤波副本按仿真时间差分得到，写入 PhysX 的速度目标。滤波采用一阶低通，时间常数暂设为 1/30 秒，这是项目选择，不是天机公布的滤波参数。回合结束时清零速度目标。原 `--arm-mode position` 兼容选项和面板中的 **Position (same PD drive)** 目前使用相同驱动，额外的逐轴延迟和插值已移除。两者不能视为真机两种模式的完整复现。

### 抓放物品

以 LeRobot 录制 `20261118_164904_948090` 的首帧为初始摆放参考，用头部相机内参与安装关系反投影到 0.75 m 高的桌面。绿盘尺寸也与另外 17 张盘沿清晰的录制首帧交叉核对。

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
| [`workspace_pi05_impedance.usda`](workspace_pi05_impedance.usda) | 定义 PI05 对应的关节刚度与末端负载质量和质心。 |
| [`workspace_measured_arms.usda`](workspace_measured_arms.usda) | 保存录制推导出的双臂初始关节角、驱动目标和对应的连杆姿态。 |
| [`workspace_factory_robot.usda`](workspace_factory_robot.usda) | 装配舞肌双手，定义机械臂的质量、惯量、关节限位和碰撞形状。 |
| [`workspace_appearance.usda`](workspace_appearance.usda) | 定义场景材质和安装高度，并载入机器人、桌面和围挡。 |

双手装配引用 `official_wuji/` 里的模型。移动或复制场景时请保留整个目录结构，图层和模型通过相对路径引用。 [基础场景 `robot_workspace_wall_aligned_full_column.usdc`](robot_workspace_wall_aligned_full_column.usdc)

### RGB 相机预览

头部相机固定在机架上，双腕相机随各自的末端连杆运动。光心和朝向来自安装关系，焦距、主点和畸变参数来自驱动报告。 [ROS CameraInfo](camera_rgb_driver_info.json)

右手和右腕相机组件绕右腕 TCP 的 Z 轴转回了 90°，安装位置与左侧近似镜像。

下图取自一代手抓放场景的初始姿态，桌面上摆有红苹果、绿盘和黑色垫块。头部原图为 1280×720，双腕原图均为 848×480。 [头部](camera_preview/head.png) · [左腕](camera_preview/left_wrist.png) · [右腕](camera_preview/right_wrist.png)

![上方为头部画面，下方依次为左腕和右腕画面](camera_preview/rgb_camera_views.jpg)

三路相机都使用 4 cm 的近裁剪距离，以避开 CAD 相机外壳造成的遮挡。光心前 4 cm 内的物体会被裁掉。

### 控制与来源

双臂保留原部署的刚度、阻尼输入和各自的负载配置。阻尼换算采用天机 PD 文档的 `Kd = 1.5 * (1 + D_input) * TorqueMax / VelMax`，使用场景中的缩放参数并转换为弧度单位。原基于初始惯量的逐轴阻尼换算已经移除。直接打开 USD 点 Play 时，目标速度为零，维持场景初始目标；PI05 Runner 更新目标时才估计并写入目标速度。末端惯量仍有等效质量近似，力矩限制与重力补偿也没有证明与固件完全一致。实现选择和适用范围见 [PD 控制说明](PD_CONTROL.md)。

`build_pi05_scene.py` 使用当前装配与初始位图层生成两个 PI05 USD 图层，并将 `pi05_graph_controller.py` 的源码嵌入场景入口。第一代舞肌手模型的授权文件位于 `official_wuji/LICENSE`。 [Wuji Technology 模型来源](https://github.com/wuji-technology/wuji-description/tree/4feaeb69bac8e06325b090abfbb3d784a5a9194a)

### 拇指软垫

抓放场景加载 [`workspace_wuji_thumb_pads.usda`](workspace_wuji_thumb_pads.usda)。该图层把官方一代软垫版的左右拇指软垫固定到现有手模型的拇指第二节，保留源资产的三角网格、质量（每侧约 8.55 g）、惯量和碰撞过滤关系。来源为 [舞肌官方一代软垫 USD](https://github.com/wuji-technology/wuji-description/tree/4feaeb69bac8e06325b090abfbb3d784a5a9194a/hand/body-with-soft/usd)，网格和同目录的授权文件位于 `official_wuji/`。

![右手拇指第二节的官方软垫，红框标出安装位置](camera_preview/thumb_pad_detail.jpg)

软垫碰撞网格使用 PhysX 柔顺接触。当前试验参数为静摩擦 1.0、动摩擦 0.8、接触刚度 2000 N/m、接触阻尼 15 N·s/m，均为仿真估值。刚度按 1 N 作用力对应约 0.5 mm 的压缩量取初值。柔顺性由接触求解器近似，软垫网格保持固定形状。
