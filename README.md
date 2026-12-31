# 天机双臂与舞肌手 Isaac Sim 仿真

[系统架构与数据流](ARCHITECTURE.md) 介绍直接播放、离线回放、仿真推理和真机推理的区别，以及与 `robot-inference` 共享的部分。

## 1. 打开干净的仿真场景

在 Isaac Sim 6.0 中用 **File → Open** 打开 [`workspace_pi05_cameras.usda`](workspace_pi05_cameras.usda)。

- 场景包含天机双臂、舞肌 2.2 双手、头部和双腕 RGB 相机、750 mm 高的桌面和三面围挡。桌面是空的，场景里也没有录制回放或预设运动轨迹。
- 双臂从 `af9407e` 记录的实机初始角度开始，手指使用模型的初始姿态。只查看模型和安装位置时，打开场景即可。
- 点 **Play** 启动双臂普通关节阻抗。遇到 **ScriptNode Warning** 时，请先确认场景来源可信，再为当前会话启用脚本。停止再播放会重建两个控制器。无需运行推理、回放程序或连接真机。
- 在新机器上首次使用前，需单独[安装天机离线计算模块](#控制与来源)。缺少模块时脚本会提示错误并暂停播放。
- 默认从全局第三视角查看。也可从视口的 **Perspective** 菜单切到头部或任一腕部相机。

## 2. 从推理面板打开仿真

使用舞肌 2.2 时，模型和控制循环由独立的 `robot-inference` 仓库提供。单独打开 USD 或离线回放无需模型服务。

1. 在 Linux 桌面打开「推理与接管」，将「执行环境」切到 **Isaac Sim 仿真**。
2. 选择[咖啡机与柔性纸杯](workspace_coffee_paper_contact.usda)、[咖啡机与刚性杯](workspace_coffee.usda)或[空桌](workspace_pi05_cameras.usda)，点击 **打开仿真窗口**。预览停在初始姿态，可以调整视角。更换场景后点击「载入所选场景」。
3. 需要推理时选择匹配的模型和权重，点「启动推理服务」。服务就绪后设置步数、侧别和 RTC，点击 **开始仿真推理** 或按 F10。也可跳过预览直接开始推理。
4. 按 F10 或 Esc 停止本轮。再次运行时复用窗口，重置机器人和物品，同一场景保留视角。

面板从 `ROBOT_SIM_ROOT` 指向的目录加载本仓库，默认路径为 `~/Data/wuji22-coffee`。Isaac Sim 安装路径由 `ISAAC_SIM_ROOT` 指定。模型服务和通信依赖的配置见 `robot-inference/SIMULATION.md`。

[仿真入口](run_sim.py)也可以从命令行调用。它从 `ROBOT_INFERENCE_ROOT`（默认 `~/robot-inference`）加载 `simulation_entry.py`，由该模块解析模型和检查点。[run_pi05_sim.py](run_pi05_sim.py) 是同一入口的别名。仿真接口的单位、相机分辨率和运行频率见[架构说明](ARCHITECTURE.md)。

### 历史抓放场景

[苹果和绿盘](workspace_pi05_pick_place.usda)保留为独立 USD，供查看几何和接触设置。面板仅提供上面的三种场景。

以 LeRobot 录制 `20261118_164904_948090` 的首帧为初始摆放参考，用头部相机内参与安装关系反投影到 0.75 m 高的桌面。根据右手三点触桌回放，机械臂、手与相机总成在落地立柱上的安装高度整体下调 13.5 mm。中央安装架的外观和碰撞网格也同步下调 13.5 mm，使两侧安装螺孔与底座对齐，立柱本体保持原位。绿盘尺寸也与另外 17 张盘沿清晰的录制首帧交叉核对。

| 物品 | 仿真尺寸 | 物理设置 |
| --- | --- | --- |
| 红苹果 | 宽 8.6 cm，高 7.9 cm | 可抓取刚体，按轻质塑料暂估 30 g，静摩擦系数 1.0，动摩擦系数 0.8 |
| 绿盘 | 外径 25.6 cm，盘沿高 1.2 cm | 固定，保留凹形内面和盘沿碰撞 |
| 黑色垫块 | 宽 13.7 cm，深 19.2 cm，高 6.5 cm | 固定，苹果从垫块上开始 |

## 场景文件与装配图层

| 文件 | 用途 |
| --- | --- |
| [`workspace_pi05_cameras.usda`](workspace_pi05_cameras.usda) | 干净场景入口，包含空桌面、机器人和三路 RGB 相机。 |
| [`workspace_pi05_pick_place.usda`](workspace_pi05_pick_place.usda) | 历史抓放场景，包含苹果、绿盘和黑色垫块。 |
| [`workspace_pi05.usda`](workspace_pi05.usda) | 双臂普通关节阻抗的基础仿真入口。 |
| [`workspace_coffee_paper_contact.usda`](workspace_coffee_paper_contact.usda) | 柔性纸杯、分块面板和 37 mm 托盘，详见[咖啡场景说明](COFFEE_SCENE.md)。 |
| [`workspace_wuji_hand_2_2.usda`](workspace_wuji_hand_2_2.usda) | 将官方 2.2 左右手装到双腕，并设置手指驱动与接触材质。 |
| [`workspace_pi05_impedance.usda`](workspace_pi05_impedance.usda) | 末端负载和基础速度阻尼数据层。播放请打开上面的场景入口。 |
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

双臂共用《天机机械臂算法资料》第三部分的普通关节阻抗计算。每个用户只需安装一次离线数学模块。在带 NumPy 的 Python 环境中执行下列命令，参数可换成含 `joint_force.py` 的源码目录。安装程序仅提取六个校验通过的 Python 文件到 `~/.local/share/tianji-wuji-sim/joint-force-v1`。算法原文件不随仓库分发。

```bash
python tools/install_joint_force.py /path/to/天机机械臂算法资料.zip
```

打开场景后点 Play，控制器读取左右臂各自的当前角度、角速度和驱动目标角，按每臂独立的模型计算重力、弹簧、耦合阻尼和软限位力矩。左臂负载用场景的 0.783 kg，右臂用 0.987 kg。场景把基础速度阻尼交给 PhysX 在步内求解。关节属性中的 1 N·m 仅限制这部分阻尼。控制器使用稳态增益，控制柜内部插补和电机驱动细节未复现。

修改 `tools/coffee_joint_impedance.py` 或 `pi05_graph_controller.py` 后，运行 `python build_pi05_scene.py`，把两份源文件重新嵌入 USD。生成脚本需要 NumPy 和 OpenUSD。第一代舞肌手模型的授权文件位于 `official_wuji/LICENSE`。 [Wuji Technology 模型来源](https://github.com/wuji-technology/wuji-description/tree/4feaeb69bac8e06325b090abfbb3d784a5a9194a)

### Wuji Hand 2.2

PI05 场景加载 [`workspace_wuji_hand_2_2.usda`](workspace_wuji_hand_2_2.usda)。双手用 [wuji-sim 的 Isaac Lab 配置](https://github.com/wuji-technology/wuji-sim/tree/af850cabfcd1b4e84b259d8930783c992263607a)指定的 `wuji-hand2-2-description==2026.11.18` Glove 版 USD，原始左右手文件和 MIT 授权在 `official_wuji_2_2/`。

2.2 自带腕部转接座和五指触觉垫，转接座的安装面与腕部相机支架外侧贴合。腕部仍沿用已有的等效惯量，2.2 转接座的实体安装和整套腕部负载待实测确认。

双手沿用官方关节限位和碰撞过滤，手指驱动、等效电机惯量及力矩限制按 wuji-sim 的 MIT 示例设置。手部接触材质的静、动摩擦均为 0.7，触觉垫使用源资产的刚体碰撞。

![抓放场景中的 Wuji Hand 2.2 Glove 右手](camera_preview/wuji_hand_2_2_detail.jpg)
