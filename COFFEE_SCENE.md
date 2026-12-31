# Wuji Hand 2.2 咖啡场景

在 Isaac Sim 中打开 `workspace_coffee.usda` 或柔性纸杯入口 `workspace_coffee_paper_contact.usda`，点 **Play** 即可启用双臂普通关节阻抗。新机器需先按[控制说明](README.md#控制与来源)安装天机离线模块。请仅在信任场景时允许 ScriptNode 执行。播放只运行物理和控制，不会自动启动推理、轨迹回放或连接实机。

![四只嵌套纸杯和托盘上的同款刚性杯](coffee_preview/NestedCups.png)

两个面板入口都使用 `Wuji22_coffee_photo.zip` 12 月 31 日 12:47 版的工作台布局。杯架上有四只独立嵌套的杯子，托盘上另放一只同款杯，黑色杯盖单独放在桌上。可查看[工作台全景](coffee_preview/Station1231.png)、[头部相机画面](coffee_preview/Head1231.png)和[杯盖近景](coffee_preview/CupLid.png)。

若要还原原始建模包中托盘空置的状态，可在 Isaac Sim 中直接打开以下场景。

| 文件 | 初始状态 |
| --- | --- |
| [workspace_coffee_photo.usda](workspace_coffee_photo.usda) | 四只刚性杯嵌套，制冰机合盖 |
| [workspace_coffee_photo_flex.usda](workspace_coffee_photo_flex.usda) | 四只柔性杯嵌套，制冰机合盖 |
| [workspace_coffee_photo_capped.usda](workspace_coffee_photo_capped.usda) | 三只刚性杯嵌套，第四只放在桌面，黑盖靠重力落到杯口 |
| [workspace_coffee_photo_open.usda](workspace_coffee_photo_open.usda) | 开盖 106°，空冰篮 |
| [workspace_coffee_photo_ice.usda](workspace_coffee_photo_ice.usda) | 开盖 106°，冰块仅作展示，不参与碰撞 |

## 数据和坐标

- 参考录制为 `20261218_cup/lzy/layer0_20261218_114005_489092`。取头部彩色图和前 12 帧深度的逐像素中位数，用录制内参反投影，再按安装外参定位。根据可见表面手工拟合简化几何。金属托盘反光、机背遮挡，不能从这些数据恢复所有细节。
- 保留原桌面 Z = 750 mm。点云中部分桌面样本低约 17–22 mm，物件底部按仿真桌面落地。未调整机器人标定。
- `coffee_start.usda` 仅覆盖本场景的初始姿态。使用左右臂和左右手各自首条 joint_states 的 54 个角度，手指从弧度转为度。根据关节坐标系计算各连杆初始变换，同时写入关节状态和驱动目标。
- 咖啡机沿用原场景坐标原点 (−125, 562, 750) mm。接水盘前沿中点投影为 (−125, 548, 750) mm。Y 轴正向从机器人指向机器后部。纸杯中心线 XY 为 (−116, 610) mm，较点云初估向机器人挪了 8 mm，避开简化机身。新版杯盖中心 XY 为 (93, 596) mm，冰铲原点 XY 为 (236, 516) mm。

## 资产和精度

实机经用户确认为 [德龙 ECAM23.420.SB](https://www.delonghi.com/de-de/p/magnifica-s-ecam23.420.sb-magnifica-s-kaffeevollautomat/ECAM23.420.SB.html)。[德龙 ECAM23420 说明书第 38 页](https://dls.delonghigroup.com/files/docs/5/JP-5713231331.pdf#page=38) 给出的参考尺寸为 238 × 430 × 350 mm。这版外观参考[实机的面板和俯视照片](https://haberl-kaffee.at/product/delonghi-ecam-23-420-s-neugeraet/)、[商品展示图](https://www.allkind3d.com/buy-3Dmodel-coffee-machine-Delonghi-Intensa-ECAM-23.420.SB)和现场录制重新绘制，未使用商业网格或贴图。实测 USD 可见包围盒约 238.0 × 430.3 × 350.1 mm，包含凸起件。尺寸和位置以毫米为建模单位，输出为米。

- `coffee_ecam23420.usdc` 是两个场景入口共用的自包含模型。托盘上表面距桌面 37 mm。参照录制时的最高档和[同型号规格表](https://walzer.de/produkt/delonghi-ecam23-420-sb-kaffeevollautomat-4-ECAM23.420.SB.html)，双出液口最低点到托盘的净高取 142 mm，尚未在现场直接量测。模型固定在该档位。可在 `build_ecam23420.py` 中调整 `SPOUT_CLEARANCE` 后重新生成。两个喷嘴、滑座、拉环和四个对应碰撞体一起升降。格栅开口、按键、旋钮和蒸汽棒为静态细节，未模拟液体。
- `coffee_machine.usdc` 保留初版简模，供重建时读取接触几何。新版生成后可独立引用，不依赖初版文件。
- `coffee_props.usdc` 包含悬挂式杯架、制冰机、冰铲、杯盖及托盘上的刚性纸杯。制冰机透明盖通过铰链开合，范围为 0–106°。冰铲、杯盖和刚性纸杯均可移动，建模质量分别为 34 g、4 g 和 9 g。黑盖外径 83.6 mm，盖底空心，由环形支承面承托。未模拟卡扣变形或密封。
- `rack_mount.usda` 将可取出的嵌套杯装入杯架，六枚弹簧挡片支撑最外层卷边。刚性杯高 97.5 mm，杯口外径 81.2 mm，初始杯间高差 8.45 mm。`cup_stack.usdc` 和托盘上的 `Props/Cup` 使用同一刚性杯生成函数，每只杯有 24 段杯壁、24 段卷边和一个内凹杯底碰撞体。
- 柔性入口使用 `cup_stack_flex.usdc` 和 `coffee_served_flex.usdc`。每只薄壳杯有 1,009 个节点和 1,692 个三角形。原包的折边与卷边已附着到加强环，沿四处折线拆分求解网格，内侧节点径向内收 0.01 mm 以避免重合。折线两侧仍附着到同一个活动加强环，杯底不会固定到托盘。原有 865 个节点的编号保留，新增节点排在末尾。双臂和手的控制参数未变。
- `coffee_ice.usdc` 仅供开盖展示冰块的场景引用。

使用安装了 OpenUSD、NumPy 和 SciPy 的 Python 运行 `python build_ecam23420.py` 可单独更新咖啡机。执行 `python build_coffee.py` 可重新生成全部七份资产。工作台配件及展示冰块由 `build_coffee_station.py` 生成，嵌套杯和托盘杯由 `build_coffee_cups.py` 统一定义。单独更新杯子和杯盖可运行 `python build_coffee_station.py`。这些命令保留相机和机器人起始姿态。

## 接水托盘和豆仓盖

- [ECAM23.420.SB 零件表第 6 页](https://remontkofemashin.ru/files/uploads/schemy/ECAM23.420SB.pdf#page=6) 的 016 号杯托对应 6013210411，按[备件尺寸](https://schraub-doc.de/k-6013216181-abtropfschalenabdeckung-delonghi-6013210411-silbern-kaffeemaschine)设置整片金属托板为 220 × 132 mm。中央外缘向机器人伸出 14 mm，门板底部向机身内收 7 mm，从中央外缘到门板底部约 130 mm。机背相应收短 14 mm，维持整机总深度。背部受遮挡，具体轮廓为估计。
- 舱盖横向中央比两侧高约 5 mm，前后采用不同弧度。银色仓体上缘、黑色盖板、小盖和开槽共用一个曲面。弧高来自图像估计，未直接量测。
- 托盘支撑面为连续平面。底部拉手凹口、格栅小孔和舱盖细节按简化碰撞体处理，接触位置可能与外观不同。
- 金属托盘的深度反光明显。用同一只纸杯作参照，按附近桌面拟合局部平面。12 月 18 日开头 12 帧和约第 16–17 秒两段中，杯口附近的点高出桌面约 127.8 和 90.6 mm，相差 37.2 mm。按实拍前沿可见高度单独估计约 35 mm。这版取 37 mm，仍需实物量测确认。保留纸杯模型高度 97.5 mm，以便与 27 mm 版对照。两版的杯子初始位置均比支撑面高 0.6 mm，播放后由重力落稳。

## 机身侧壁

![长侧壁正俯视，图上方为机背](coffee_preview/Plan.png)

从上方看，左右长边在机身中段最宽，向机头和机背连续收窄。参考[同型号斜俯照片](https://haberl-kaffee.at/product/delonghi-ecam-23-420-s-neugeraet/)的右侧上沿，采用左右镜像的二次曲线。录制点云对两侧的覆盖不完整，左右对称、弧度和最宽处的位置均为建模估计。

在机身局部坐标中，Y = 250 mm 处宽 238 mm，向前或向后 150 mm 处的设计内收量为每侧 5.5 mm。独立读取成品 USD 顶板网格，在 Y = 110、250、390 mm 三处测得宽约 228.4、238.0、228.4 mm。这里量的是机身，接水托盘保留原有外缘和 37 mm 支撑面高度。

参数位于 `build_ecam23420.py` 中的 `SIDE_MID_Y`、`SIDE_SPAN`、`SIDE_INSET`。顶板、侧壳、水箱和散热孔共用侧壁轮廓。16 个碰撞体中仅机身和顶板的网格随本次侧壁调整更新。

## 银色前壳和温杯板

![银色前沿与温杯板正俯视](coffee_preview/Profile.png)

12 月 14、18、21 日的点云在距桌面约 302 mm 的水平截面上，距机身中心左右各 100 mm 处的整体二次曲线拟合后收量分别约 10.8、11.9、11.2 mm。该拟合把左右转角也算进了前沿。建模时保留浅弧前脸，前沿后收参数为 6 mm，外前角半径为 4 mm，温杯板前角半径取 10 mm。曲面参数来自外观比对。

温杯板前沿、孔列及铭牌随前壳调整，板后缘和豆仓保持原位。蒸汽旋钮沿弧面切线安装，支座向后延长，喷管位置不变。机身、顶板和蒸汽棒支座的碰撞体同步修改。侧面圆角、下部弧度和孔列位置是建模近似。机身在距桌面 114 mm 以下逐渐减小后收量，在托盘附近保留上部弧度的 16%。

将顶板、机壳和前壳网格边缘按安装外参、录制内参和畸变系数投影到 640 × 480 图像，在第 161–166 行（从 0 开始）逐行量取最外侧投影之间的间距，取中位数。上一版直侧壁和 12 mm 前角得到 123.0 px。统一前角半径为 4 mm 时，直侧壁对照得到 124.2 px，当前弧形侧壁得到 119.7 px。12 月 18 日实拍靠灰度边缘估计约 118 px。几何投影和图像边缘的量法不同，反光、遮挡和曝光会影响后者。

## 控制面板

以正面银色机壳为基准，沿机身前后方向量凸出距离。分别取 12 月 14、18 和 21 日三次录制的前 12 帧深度中位数，用屏幕两侧的机壳拟合局部平面，再按相同高度比较液晶显示区和旋钮。三次估计的显示区凸出量约 40–41 mm，旋钮约 56–58 mm。高光、遮挡、深度和彩色图的对齐误差会影响结果。

整块面板前移 8 mm，保留 8° 后仰角。参照[同型号侧面照片](https://coffeeone.com.ua/image/cache/catalog/Delonghi/ECAM%2023.420%20SB/224204-960x720.JPG)将黑色外壳的顶部和底部做平，背部接入机身。模型的液晶显示区中心凸出约 41 mm，黑色玻璃中央约 44 mm，旋钮正面约 56 mm。面板和旋钮的碰撞体跟随外观更新，按钮仍为静态细节。

## 验证和预览

弧形侧壁版的[独立模型](coffee_preview/Studio.png)、[斜俯视](coffee_preview/Top.png)、[正俯视](coffee_preview/Plan.png)、[前沿](coffee_preview/Profile.png)和[头部视角局部](coffee_preview/HeadCrop.png)为调整出液口之前的 Blender Cycles 静态渲染，使用独立灯光。头部视角保留安装位姿，采用录制焦距和主点的针孔投影，未模拟镜头畸变，仅用于观察外形。

以下是出液口升至 142 mm 后的 Isaac Sim 6.0 渲染，包括[托盘近景](coffee_preview/Tray.png)、[弧面舱盖](coffee_preview/Lid.png)、[按键特写](coffee_preview/Controls.png)、[面板侧面](coffee_preview/SidePanel.png)、[全景](coffee_preview/Whole.png)和[场景头部相机](coffee_preview/Head.png)。

在同一光心用录制内参和畸变渲染两张 640 × 480 预览，分别对应[原安装角度](coffee_preview/Match.png)和[当前默认角度](coffee_preview/MatchPitch.png)。在第 263 和 280 列附近比较托盘前沿亮线，原角度约在第 306 行，当前角度和实拍均约在第 309 行。图像从 0 开始计数，边缘读数受反光和阴影影响。

两个入口均通过 OpenUSD 组合和网格拓扑检查，咖啡机 16 个碰撞体在两个入口的几何与世界变换一致。初始杯口到出液口下缘的垂直间距约 43.9 mm，落稳后约 44.5 mm。保留旧模型喷嘴碰撞柱相对可见开孔的 0.4 mm 高度差。

## 头部画面亮度

仅在 `workspace_coffee.usda` 中覆盖 `/Workspace/Environment/HeadRGB` 的 `exposure:responsivity` 为 0.5954423，约为基础相机的 54%。其他场景、腕部相机和环境灯光保持原值。用 Isaac Sim 渲染多档响应系数，按 12 月 18 日的录制比对 8 位灰度。整幅图中位数从 171 降至 127，实拍为 125。桌面区域为 137，实拍为 131。银色机壳局部两者均为 100。后墙和杯子仍偏暗，单一曝光设置无法同时补偿局部材质和照明差异。

## 轨迹回放

### 加固卷边和杯底的纸杯

单独打开 `workspace_coffee_paper.usda` 可使用加固纸杯。它继承 `workspace_coffee.usda` 的 37 mm 托盘及起始姿态，点击 Play 不会自动播放录制。原入口仍使用刚性杯。使用下方的动作回放工具时，两个命令的 `--scene` 都可以指定这个新入口。

杯壁采用 0.4 mm 薄壳。杯口卷边和杯底折边分别通过顶点约束连接到随杯运动的刚体，中心杯壁可以弯曲。两端各分配 0.75 g，薄壳约 7.5 g，总质量仍约 9 g。刚体没有与手、机壳或托盘绑定。沿用先前柔性实验的 120 Hz GPU 物理、喷嘴凸棱柱碰撞和加厚至托盘内部的支撑碰撞体，托盘顶面保持原高度。

杨氏模量取 500 MPa，泊松比取 0.3。依据 [NVIDIA 的薄壳示例与材料限制](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/110.1/dev_guide/deformables/deformable_bodies.html#material-limitations)，显式设置 `surfaceBendStiffness` 约 45.79 MPa，位置求解迭代 64 次。材料、两端的刚性近似和质量分配尚未用实物压缩试验标定。

用于前后对照的视频沿用独立的 **27 mm 托盘**、高位出液口、按惯量估算的臂阻尼及相同右侧 action。杯身短径从未受力的 68.2 mm 缩到 61.9 mm，原薄壳约 47.7 mm。杯口短径最低约 77.5 mm，原薄壳约 57.5 mm。两次回放中杯底最低点较落稳时升高约 7 mm，超过 1 mm 的时间为 13 拍，随后滑落。前 6 秒杯底中心漂移约 0.5 mm。抓紧时杯口顶点沿工作台纵向最多进入机壳表面约 1.2 mm。将接触求解次数和碰撞对刷新频率加倍后，这一局部穿透仍存在。位置迭代降至 32 次时没有明显抬升，因此不能用这一版来确定真实抓力或预测抓取成功率。

### 杯口弯曲与咖啡机接触实验

当前 `workspace_coffee_paper_contact.usda` 使用 37 mm 托盘、高位出液口、嵌套式薄壳杯、整圈加固卷边和分块机身。下方分段卷边实验是早期版本的结果。

- `workspace_coffee_flex_rim.usda` 继承整圈加固杯，停用原卷边刚体及其顶点约束。144 个顶点分给六段独立运动的弧，每段约 0.125 g。弧之间由连续的薄壳网格连接，手指施力时杯口可以压扁。分段数和材料参数仍需实测校准。
- `workspace_coffee_paper_contact.usda` 将原机壳碰撞体换成左、右、上、下、正面五个凸包，沿用原边界采样点，在分界处补上后侧封口。机身外观不变。每块显式应用 `PhysxCollisionAPI`，接触偏移 0.5 mm，静止偏移 0。杯壁和杯口共同参与碰撞，杯底由托盘支撑，左右喷嘴各有碰撞体。

```bash
mkdir -p coffee_private
~/isaacsim-6.0.0/python.sh tools/coffee_action_replay.py \
    --scene workspace_coffee_paper_contact.usda --npz /path/to/aligned.npz \
    --frames 380 --paper-substeps --output coffee_private/contact.npz
python tools/coffee_paper_gaps.py --npz coffee_private/contact.npz \
    --output coffee_private/contact.csv
```

第二条命令需要 NumPy 和 OpenUSD。每个物理步记录杯底相对托盘顶面的高度、相对起始值的抬升、杯口对径的最小值和最大值、机身正面间隙估计及喷嘴距离下界。杯子移出托盘以后，杯底低于托盘顶面不代表穿过托盘。正面间隙用杯壁顶点相对中心面板凸包的平面距离估算，负数表示顶点进入碰撞体。喷嘴距离下界为零时，不能据此判定接触。该工具不计算力。[Omni Physics 110.1 的已知限制](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/110.1/dev_guide/guides/current_limitations.html)说明柔性体不提供常规接触报告。

服务器在前次咖啡实验的基础场景上以 30 Hz 回放右侧 action，物理频率 120 Hz，手臂阻尼按惯量估算。两次回放各 380 拍，杯口短径从约 77.5 mm 降至 68.4 mm。杯底最高分别抬升 6.18 和 6.04 mm，随后滑回托盘。机身正面最大顶点穿入约 0.31 mm，外观网格约 0.33 mm。喷嘴碰撞体间距均大于 27 mm。另一组未显式应用机身接触偏移接口的试验能移走杯子，不能和保留原碰撞设置的结果混用。当前工作区的手臂阻尼配置与这组实验不同，复跑时应检查日志中的 `REPLAY` 配置。

### 用录制的 action 做物理回放

`tools/coffee_action_replay.py` 在 Isaac Sim 6 的 Python 环境离线运行。默认只将录制的右臂 7 轴、右手 20 关节绝对位置指令送进 PhysX，不连接实机。录制中没有左侧指令，左臂和左手始终保持场景的初始目标。需要场景预先配置好与录制匹配的起始姿态。

```bash
mkdir -p coffee_private
~/isaacsim-6.0.0/python.sh tools/coffee_action_replay.py \
    --scene workspace_coffee.usda --npz /path/to/aligned.npz \
    --frames 450 --output coffee_private/action.npz
python tools/coffee_trajectory.py --scene workspace_coffee.usda \
    --npz coffee_private/action.npz --output coffee_private/action.usdc
```

第一步计算物理响应，第二步在安装了 NumPy 和 OpenUSD 的环境中烘焙为可拖时间轴的动画。省略 `--frames` 可运行全部有效帧。输入需要同目录的 `manifest.json`，输出须使用新文件名。仓库默认场景使用刚性杯。柔性实验需将第一步的场景换为单独的薄壳场景，杯壁网格路径为 `/Workspace/CoffeeStation/Props/PaperTrial`。导出时用同样安装关系的基础场景，杯壁顶点逐帧写入，柔性实验的导出动画中杯盖保持静止。

使用 30 Hz 对齐数据时，每条目标保持 4 个物理步。双臂与直接点 Play 共用同一个 120 Hz 控制器。手指沿用 [wuji-sim 的 MIT_V2 设置](https://github.com/wuji-technology/wuji-sim/blob/af850cabfcd1b4e84b259d8930783c992263607a/README.md#L102-L118)，默认刚度 1 N·m/rad，阻尼 0.03 N·m·s/rad，目标速度与前馈力矩为零。

- `--source action` 默认回放右臂与右手的指令。对照组 `arm-action` 只把右手换为实测角，`state` 则将右侧全部换为实测角。
- `command_time` 是下发时刻，`sample_time` 是该拍结束时刻，`substep_time` 是每个物理步结束时刻。动画中的 `time` 从第一帧求解结果开始计时。
- `targets_rad` 是实际提交的目标，`q_rad` 是每拍末实测的仿真关节角。`q_substeps`、`dq_substeps` 和 `gravity_nm` 保存每个物理步的角度、角速度和前馈补偿。`pd_estimate_nm` 保存步末的驱动力矩估计，手臂部分只包含基础速度阻尼。右臂完整估计见 `arm_applied_estimate_nm`。`projected_nm` 是 PhysX 关节反力沿关节轴的投影。这些量均不能直接读作指尖接触力。
- `--compact-buffers` 只缩小本次会话的临时 GPU 缓冲区。运行后检查 PhysX 日志，若发生溢出或内存分配失败，请弃用该结果。

在 27 mm 托盘、高位出液口及旧版手臂惯量阻尼场景中，分别跑了 450 拍。柔性杯采用 120 Hz 物理步，刚性杯采用原场景的 60 Hz 物理步。以下各列分别在同一杯型内对比。短径取杯身中部同一圈对置顶点距离的最小值，未挤压时约 68.2 mm。力矩取第 225 至 284 拍内右手食指根部屈伸轴投影力矩的绝对值均值。

| 右臂目标 | 右手目标 | 柔性杯最小短径 | 柔性杯实验食指关节力矩 | 刚性杯最低点最大离台高度估计 |
|---|---|---:|---:|---:|
| 实测角 | 实测角 | 51.5 mm | 0.063 N·m | 56.8 mm |
| 指令 | 实测角 | 50.3 mm | 0.084 N·m | 0.18 mm |
| 指令 | 指令 | 47.6 mm | 0.107 N·m | 0.28 mm |

柔性杯三组的杯底均未整体离台。默认 GPU 缓冲区复跑指令组，最小短径为 47.7 mm。薄壳材料参数没有实测校准。刚性杯的高度按几何轮廓估算，亚毫米变化不视作成功抓起。

### 对比右手 MIT_V2 录制的实机与仿真力矩

仅离线读取同一轮的 `session.json`、`hand_control.json` 和 `hardware.jsonl`，无需深度图。以下命令各用一个全新的输出路径。将 `RUN` 替换为右手任务目录，`SCENE` 指向两次共用的场景。示例中的 5 到 10 秒是可更换的统计区间。

```bash
RUN=/path/to/inference_session
SCENE=workspace_coffee_paper_contact.usda
OUT=$(mktemp -d)
~/isaacsim-6.0.0/python.sh tools/coffee_action_replay.py \
    --scene "$SCENE" --rollout "$RUN" --output "$OUT/scene.npz"
~/isaacsim-6.0.0/python.sh tools/coffee_action_replay.py \
    --scene "$SCENE" --rollout "$RUN" --recorded-hand --output "$OUT/recorded.npz"
python tools/coffee_rollout_compare.py --rollout "$RUN" \
    --baseline "$OUT/scene.npz" --recorded "$OUT/recorded.npz" \
    --window 5 10 --output "$OUT/torques.csv"
```

- 两次均以首条反馈初始化右臂及右手，后续只回放位置指令。手臂指令从度换算为弧度，手指本身使用弧度。左侧保留场景初始目标。
- `--recorded-hand` 只在本次 PhysX 会话里写入右手各关节回读的 Kp、Kd 和实际力矩上限。上限已经包含百分比设置。场景文件不变。
- 每个物理步开始时取迄今最新的已发指令。若下发频率高于物理频率，可能略过两步之间的中间指令。`hardware_times` 是原始指令时刻，`hardware_rows` 和 `substep_targets_rad` 是每步选用的行号和实际输入。`targets_rad` 在此模式下仅保留每个 30 Hz 输出帧第一步的目标。
- 比较工具按主机单调时钟将仿真步末值插到 SDK 反馈接收时刻，排除连续重复帧和无重叠区间。主指标为 `projected_nm` 相对实机 `effort_nm` 的均方根误差。另列出仿真角度误差及步末 PD 估算误差。实机反馈是关节净力矩估计，接收时间也包含通信延迟。不能从误差直接推断杯壁接触力。

### 双臂普通关节阻抗回放

回放默认使用已安装的天机离线模块，也可用 `--tianji-impedance DIR` 指向可信的第三部分源码目录。右手任务的 `--rollout` 记录须为 `arm_mode=joint_impedance`。左臂保持初始目标，两臂各自使用仿真反馈计算力矩。

下面用 37 mm 托盘场景回放 15 秒。比较时用已保存的同一场景和同一条录制的回放文件作为基准。此前五条取杯轨迹对照使用了单独的 41 mm 托盘实验场景，复核那组结果时须使用对应的场景文件。比较工具需要 NumPy 和 OpenUSD，也可用 `--model flange_model.json` 代替 `--scene`，读取预先导出的同一场景运动学数据。

```bash
RUN=/path/to/inference_session
SCENE=workspace_coffee_paper_contact.usda
OUT=$(mktemp -d)
~/isaacsim-6.0.0/python.sh tools/coffee_action_replay.py \
    --rollout "$RUN" --scene "$SCENE" --frames 450 --paper-substeps --recorded-hand \
    --output "$OUT/new.npz"
# 可选，已有历史对照数据时使用
python tools/coffee_flange_metrics.py --scene "$SCENE" --rollout "$RUN" \
    --baseline /path/to/previous.npz --candidate "$OUT/new.npz"
```

- `JointForce` 分别使用左右臂的动力学模型、场景负载和资料中的稳态 IMP 增益。每个物理步读取仿真关节角和角速度，转换为度、度每秒，用该步开始时最近的硬件目标近似内部参考。资料未提供控制器内部的轨迹插补。
- 基础速度阻尼由 PhysX 隐式求解，系数为 0.1 N·m/(°/s)，单独限幅 ±1 N·m。重力、弹簧、耦合阻尼和软限位由第三部分计算。
- `arm_torque_nm` 记录右臂算法在步首的完整输出，`arm_external_nm` 为扣除基础速度阻尼后的外加力矩，`arm_applied_estimate_nm` 为外加力矩与步末估算阻尼之和。左臂对应字段以 `left_arm_` 开头。另存右臂 `arm_physx_gravity_nm` 仅供对照，不叠加到驱动上。
- 比较工具校验初始关节角、原指令行号、每步目标和右手控制参数一致。将实机编码器反馈按时间戳插值到步末，不拟合时间偏移。按同一模型把七轴角度换算到 Link7_R 局部点 (0, −95, 0) mm。位置指标为三维距离的均方根，朝向指标为相对旋转角的均方根。该方法不能检验两侧共用的安装标定偏差。

### 既有回放包与实测角动画

用 Isaac Sim 打开本次回放包内的任一入口，点击 Play 或拖动时间轴。保留解压后的相对目录结构。两份回放均已停用物理计算和控制图，避免再次求解时改变录制结果。原始录制、轨迹和回放包不随公开仓库分发。

- `coffee_private/measured.usdc` 直接按实机关节反馈计算各连杆姿态。杯子和杯盖保持固定，可检查手与道具的几何关系。
- `coffee_private/simulated142.usdc` 播放高位出液口物理实验的结果，包含模拟的关节、杯子和杯盖运动。旧包中的 `simulated.usdc` 为早期实验结果。

在安装 NumPy 和 OpenUSD 的环境中，可从同目录含 `manifest.json` 的对齐数据重新生成关节回放。输出文件需使用新名称。

```bash
python tools/coffee_trajectory.py --scene workspace_coffee.usda \
    --npz /path/to/aligned.npz --output coffee_private/replay.usdc --fps 30
```

这次从 `33bb5a3` 导出的 Wuji 2.2 基础场景运行，叠加本次咖啡资产和相机亮度调整。取第 1–1118 行有效数据，跳过无效的第 0 行。每帧包含左右臂和双手共 54 个实测关节角，采样率 30 Hz，首尾相差约 37.23 秒。物理实验在 Isaac Sim 6.0 中先静置 18 拍，再逐拍把实测角作为关节位置目标，杯子和杯盖自由运动。实测角和当时控制器收到的目标角可能有差异，物理回放还会引入一次跟踪误差。回放工具仅生成动画，不运行控制器。

### 高位出液口物理回放

在相同的弧形侧壁、37 mm 托盘和实测角轨迹下，对照 114.6、140 和 142 mm 三种出液口净高。前 480 帧的模拟关节角和纸杯、杯盖位姿逐帧相同。三次抓取中，手和杯子都没有碰到出液口。实拍中手取走纸杯，仿真中杯子留在托盘。

142 mm 场景完整回放 1,118 帧，每帧都有杯子与托盘的接触点。小指在 5.23 秒碰托盘，食指在 5.57 秒碰机壳，拇指在 7.20 秒碰杯。7.33 至 9.30 秒间杯子贴着机壳。约 9.30 秒拇指脱离杯壁，食指仍与杯子接触。杯子在 9.57 秒倾斜约 12.2°，随后回正，最终平移 14.1 mm。杯底中心因倾斜升高约 6 mm，杯底最低点仍贴近支撑面。按 28.5 mm 杯底半径和每帧姿态估算，最低点的最大间隙不足 0.01 mm。右臂七轴和右手 20 关节相对实测角的跟踪误差均方根分别约 0.18°、1.13°。

另用同一录制对齐后的右臂、右手 27 维绝对位置指令替换右侧实测角，左侧保持实测角。前 480 帧杯子最大倾角 17.3°，最终平移 32.5 mm，每帧仍有托盘接触。该测试使用 30 Hz 采样的指令，未重现设备内部控制。

### 早期托盘实验

改侧壁前，27 mm 托盘物理实验中杯子被带倒，37 mm 版中杯子留在托盘，最终水平位移约 2.8 mm。两版均未完成盖盖动作。

在第 231 帧（7.70 秒）直接按实测角摆放时，右手小指、无名指的指尖碰撞网格在托盘投影范围内的最低点分别低于支撑面 9.1 和 10.2 mm。物理回放中两者分别高出约 0.5 mm 和低于约 0.3 mm。几何差异还受安装、手部形状和托盘几何等多项误差影响。仅靠这一帧无法确定应如何调整桌面或托盘。

配套记录中，`contacts.csv` 保存机器人与场景物件的接触报告区间，`tracking.csv` 保存两版逐帧的跟踪误差、杯子和杯盖位姿。`tips.csv` 覆盖 37 mm 版第 120–329 帧，记录指尖碰撞网格与托盘面的垂直间距。正值代表高于支撑面，负值代表低于支撑面，投影不相交时记为 NaN。位移按模拟与实测姿态下同一指尖的网格顶点均值之差计算，单位为毫米。

## 头部相机俯仰对照

`workspace_coffee.usda` 默认将 HeadRGB 围绕局部 X 轴向上转 0.46°，俯角约从 35.05° 变为 34.59°。原对照入口 `workspace_coffee_pitch.usda` 继承同一角度，不再叠加旋转。该调整只用于咖啡场景，光心、内参、腕部相机、支架和基础安装外参均保持原值。

下列误差来自初版简模的历史对照。将初版 [Match.png](coffee_preview/legacy/Match.png) 中的像素转换成视线，在同一光心旋转后用录制的 640×480 内参和畸变投影到原图。手工取咖啡机 12 点、后墙 2 点，以 soft-L1 损失拟合。另留出制冰机、杯、盖、杯架及双手共 17 点检验。误差为二维像素欧氏距离的均方根。拟合点由 6.06 降到 5.37 px，留出点由 8.58 降到 8.31 px，杯架由 14.16 增至 16.37 px。使用相同拟合点放开三轴时留出误差为 8.54 px。标记、重建和录制本身均有误差，结果仅供画面对照。

三组深度数据（12 月 14、18、21 日）中桌面点到名义桌面的绝对距离中位数由 15.2–16.2 mm 降到 11.4–12.3 mm。后墙点到仿真墙面的距离中位数由 3.2–3.3 mm 增至 4.7–5.2 mm。放开桌面高度偏差后估得约 12–13 mm 的相对高度差，尚不能单独归因于光心或桌面。

## 替换本地咖啡机外观

[AllKind3D 的 ECAM23.420.SB](https://www.allkind3d.com/buy-3Dmodel-coffee-machine-Delonghi-Intensa-ECAM-23.420.SB) 为收费资产。当前场景没有附带此资产。取得可用于目标场景的授权后，在 Linux 上将模型和贴图按原相对路径解压到本地私有目录。保留 OBJ 同目录下的 MTL。以下命令使用 Isaac Sim 6 的离线转换器，默认安装位置为 `~/isaacsim-6.0.0`，可用 `ISAAC_SIM_PATH` 指定。

```bash
bash import_coffee_visual.sh /path/to/machine.obj
```

也可传入 FBX。旧参数 `--pitch` 仍可用，两种入口均包含 0.46° 上抬。程序会将独立的预览入口写到 `coffee_private/ecam-*/workspace_coffee_ecam.usda`。仅引用新外观，已有碰撞体继续参与物理计算。不要将购买的文件、贴图或转换结果提交到公共仓库。

- 选用仅包含咖啡机的文件，排除地板、道具和摄影棚。程序会等比缩放至 238 mm 宽，将包围盒前沿中点对齐到当前接水盘前沿中点的桌面投影。朝向错误时可用 `--up Y` 或 `--up Z` 覆盖上轴，再按需用 `--yaw 90`、`180` 或 `270` 调整水平朝向。
- 在用于接触任务前，应核对托盘、出液口、蒸汽棒和纸杯的位置及贴图。包围盒对齐不能保证内部结构和原碰撞体吻合。当前仅用带材质的测试 OBJ 核验了两种相机视角和 16 个碰撞体的位置。
